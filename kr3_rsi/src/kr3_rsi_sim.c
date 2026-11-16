/*
 * kr3_rsi_sim - simulates the KR C4 side of KUKA RSI over UDP (L2 protocol SIL).
 *
 * Every cycle (4 ms default, 12 ms optional) it sends a <Rob> state packet to the client,
 * waits for the <Sen> reply that echoes the same IPOC, and applies the absolute axis
 * correction AK through a pure delay and a first-order lag (the P4 twin knobs), limited
 * by the KR3 R540 datasheet axis ranges and speeds. Like the real controller it stops RSI
 * motion after too many consecutive late or missing replies (exit code 3).
 *
 *   kr3_rsi_sim --client-ip 127.0.0.1 --client-port 59152 [--cycle-ms 4] [--lag-ms 0]
 *               [--delay-cycles 0] [--max-late 100] [--drop-rate 0.0] [--duration-s 0]
 *               [--init "0,-90,90,0,90,0"] [--stats file] [--seed N]
 *               [--corr-limit DEG] [--corr-mon DEG] [--start-delay-s S] [--late-mode consecutive|total]
 *               [--clock-ppm PPM]
 *
 * Controller-side configuration of krc_files/kr3_rsi (AXISCORR limit, AXISCORRMON, ETHERNET
 * Timeout) and the operator delay before RSI_ON are reproduced so the L3 sequence can be
 * rehearsed at L2. KUKA does not state whether the Timeout counts consecutive or all late
 * replies: --late-mode total rehearses the stricter reading.
 *
 * Exit codes: 0 normal stop (signal or duration), 2 bad arguments / socket error,
 *             3 RSI stopped because of late/missing replies, 4 AXISCORRMON exceeded.
 */
#define _GNU_SOURCE  // NOLINT(bugprone-reserved-identifier): glibc feature macro, must be defined by us
#include <arpa/inet.h>
#include <errno.h>
#include <math.h>
#include <netinet/in.h>
#include <poll.h>
#include <sched.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "kr3_rsi/rsi_protocol.h"

#define MAX_DELAY_CYCLES 256
#define HIST_BIN_US 10
#define HIST_BINS 4000 /* 0 .. 40 ms */

/* KR 3 R540 datasheet: axis ranges [deg] and rated speeds [deg/s] */
static const double kLower[RSI_NUM_AXES] = {-170.0, -170.0, -110.0, -175.0, -120.0, -350.0};
static const double kUpper[RSI_NUM_AXES] = {170.0, 50.0, 155.0, 175.0, 120.0, 350.0};
static const double kSpeed[RSI_NUM_AXES] = {530.0, 529.0, 538.0, 600.0, 600.0, 800.0};

static volatile sig_atomic_t g_stop = 0;
static void on_signal(int sig) { (void)sig; g_stop = 1; }

typedef struct
{
  const char * client_ip;
  int client_port;
  int cycle_ms;
  double lag_ms;
  int delay_cycles;
  int max_late;
  double drop_rate;
  double duration_s;
  double init[RSI_NUM_AXES];
  const char * stats_path;
  unsigned seed;
  double corr_limit;   /* AXISCORR: |AK| clamped to this [deg], 0 = off (krc_files/kr3_rsi: 5) */
  double corr_mon;     /* AXISCORRMON: |AK| above this stops RSI (exit 4), 0 = off (kr3_rsi: 6) */
  double start_delay_s; /* operator: time between launch and RSI_ON (first state packet) */
  int late_total;      /* 1: --max-late counts all late replies of the session (stricter reading
                          of the ETHERNET Timeout), 0: consecutive late replies */
  double clock_ppm;    /* controller crystal vs this PC: > 0 = the controller runs fast (shorter
                          real cycle; IPOC still counts its own ms). Real crystals: tens of ppm */
} options_t;

typedef struct
{
  uint64_t cycles, replies, late, dropped_out, malformed, wrong_ipoc, max_consecutive_late;
  uint64_t hist[HIST_BINS + 1]; /* reply latency histogram, last bin = overflow */
  double lat_sum_us, lat_max_us, lat_min_us;
  double send_jitter_max_us; /* |actual send time - scheduled| */
} stats_t;

static double ts_us(const struct timespec * t) { return (double)t->tv_sec * 1e6 + (double)t->tv_nsec / 1e3; }

static void ts_add_ns(struct timespec * t, long ns)
{
  t->tv_nsec += ns;
  while (t->tv_nsec >= 1000000000L) {
    t->tv_nsec -= 1000000000L;
    t->tv_sec += 1;
  }
}

static int parse_init(const char * s, double out[RSI_NUM_AXES])
{
  char buf[128];
  if (strlen(s) >= sizeof(buf)) {
    return -1;
  }
  memcpy(buf, s, strlen(s) + 1);  /* length checked above */
  char * save = NULL;
  char * tok = strtok_r(buf, ",", &save);
  for (int i = 0; i < RSI_NUM_AXES; ++i) {
    if (tok == NULL) {
      return -1;
    }
    char * end = NULL;
    out[i] = strtod(tok, &end);
    if (end == tok || !isfinite(out[i])) {
      return -1;
    }
    tok = strtok_r(NULL, ",", &save);
  }
  return tok == NULL ? 0 : -1;
}

static void usage(void)
{
  fprintf(stderr,
          "usage: kr3_rsi_sim --client-ip IP --client-port PORT [--cycle-ms 4|12] [--lag-ms T]\n"
          "                   [--delay-cycles N] [--max-late N] [--drop-rate P] [--duration-s S]\n"
          "                   [--init a1,..,a6] [--stats FILE] [--seed N]\n"
          "                   [--corr-limit DEG] [--corr-mon DEG] [--start-delay-s S]\n"
          "                   [--late-mode consecutive|total] [--clock-ppm PPM]\n");
}

static int parse_args(int argc, char ** argv, options_t * o)
{
  const double def_init[RSI_NUM_AXES] = {0.0, -90.0, 90.0, 0.0, 90.0, 0.0};
  o->client_ip = "127.0.0.1";
  o->client_port = 59152;
  o->cycle_ms = 4;
  o->lag_ms = 0.0;
  o->delay_cycles = 0;
  o->max_late = 100;
  o->drop_rate = 0.0;
  o->duration_s = 0.0;
  memcpy(o->init, def_init, sizeof(def_init));
  o->stats_path = NULL;
  o->seed = 1;
  o->corr_limit = 0.0;
  o->corr_mon = 0.0;
  o->start_delay_s = 0.0;
  o->late_total = 0;
  o->clock_ppm = 0.0;
  for (int i = 1; i < argc; ++i) {
    const char * a = argv[i];
    const char * v = (i + 1 < argc) ? argv[i + 1] : NULL;
#define NEED_VALUE() do { if (v == NULL) { usage(); return -1; } ++i; } while (0)
    if (strcmp(a, "--client-ip") == 0) { NEED_VALUE(); o->client_ip = v; }
    else if (strcmp(a, "--client-port") == 0) { NEED_VALUE(); o->client_port = atoi(v); }
    else if (strcmp(a, "--cycle-ms") == 0) { NEED_VALUE(); o->cycle_ms = atoi(v); }
    else if (strcmp(a, "--lag-ms") == 0) { NEED_VALUE(); o->lag_ms = atof(v); }
    else if (strcmp(a, "--delay-cycles") == 0) { NEED_VALUE(); o->delay_cycles = atoi(v); }
    else if (strcmp(a, "--max-late") == 0) { NEED_VALUE(); o->max_late = atoi(v); }
    else if (strcmp(a, "--drop-rate") == 0) { NEED_VALUE(); o->drop_rate = atof(v); }
    else if (strcmp(a, "--duration-s") == 0) { NEED_VALUE(); o->duration_s = atof(v); }
    else if (strcmp(a, "--init") == 0) {
      NEED_VALUE();
      if (parse_init(v, o->init) != 0) { fprintf(stderr, "bad --init\n"); return -1; }
    }
    else if (strcmp(a, "--stats") == 0) { NEED_VALUE(); o->stats_path = v; }
    else if (strcmp(a, "--seed") == 0) { NEED_VALUE(); o->seed = (unsigned)strtoul(v, NULL, 10); }
    else if (strcmp(a, "--corr-limit") == 0) { NEED_VALUE(); o->corr_limit = atof(v); }
    else if (strcmp(a, "--corr-mon") == 0) { NEED_VALUE(); o->corr_mon = atof(v); }
    else if (strcmp(a, "--start-delay-s") == 0) { NEED_VALUE(); o->start_delay_s = atof(v); }
    else if (strcmp(a, "--clock-ppm") == 0) { NEED_VALUE(); o->clock_ppm = atof(v); }
    else if (strcmp(a, "--late-mode") == 0) {
      NEED_VALUE();
      if (strcmp(v, "total") == 0) o->late_total = 1;
      else if (strcmp(v, "consecutive") == 0) o->late_total = 0;
      else { fprintf(stderr, "--late-mode must be consecutive or total\n"); return -1; }
    }
    else if (strcmp(a, "--help") == 0 || strcmp(a, "-h") == 0) { usage(); return 1; }
    else { fprintf(stderr, "unknown argument '%s'\n", a); usage(); return -1; }
#undef NEED_VALUE
  }
  if (o->cycle_ms != 4 && o->cycle_ms != 12) { fprintf(stderr, "--cycle-ms must be 4 or 12\n"); return -1; }
  if (o->client_port <= 0 || o->client_port > 65535) { fprintf(stderr, "bad --client-port\n"); return -1; }
  if (o->delay_cycles < 0 || o->delay_cycles >= MAX_DELAY_CYCLES) { fprintf(stderr, "bad --delay-cycles\n"); return -1; }
  if (o->max_late < 1) { fprintf(stderr, "bad --max-late\n"); return -1; }
  if (o->drop_rate < 0.0 || o->drop_rate > 1.0) { fprintf(stderr, "bad --drop-rate\n"); return -1; }
  if (o->lag_ms < 0.0) { fprintf(stderr, "bad --lag-ms\n"); return -1; }
  if (fabs(o->clock_ppm) > 10000.0) { fprintf(stderr, "bad --clock-ppm (at most 10000)\n"); return -1; }
  for (int j = 0; j < RSI_NUM_AXES; ++j) {
    if (o->init[j] < kLower[j] || o->init[j] > kUpper[j]) { fprintf(stderr, "--init outside axis range\n"); return -1; }
  }
  return 0;
}

static double hist_percentile(const stats_t * st, double p)
{
  uint64_t total = 0;
  for (int i = 0; i <= HIST_BINS; ++i) total += st->hist[i];
  if (total == 0) return 0.0;
  const uint64_t target = (uint64_t)ceil(p * (double)total);
  uint64_t acc = 0;
  for (int i = 0; i <= HIST_BINS; ++i) {
    acc += st->hist[i];
    if (acc >= target) return (double)(i + 1) * HIST_BIN_US;
  }
  return (double)HIST_BINS * HIST_BIN_US;
}

static void write_stats(const options_t * o, const stats_t * st, const char * reason, const double pos[RSI_NUM_AXES])
{
  FILE * f = stdout;
  FILE * file = NULL;
  if (o->stats_path != NULL) {
    file = fopen(o->stats_path, "w");
    if (file != NULL) f = file;
  }
  const double mean = st->replies ? st->lat_sum_us / (double)st->replies : 0.0;
  fprintf(f,
          "kr3_rsi_sim stats\nstop_reason: %s\ncycle_ms: %d\ncycles: %llu\nreplies: %llu\n"
          "late_or_missing: %llu\nmax_consecutive_late: %llu\ndropped_state_packets: %llu\n"
          "malformed_replies: %llu\nwrong_ipoc_replies: %llu\n"
          "reply_latency_us: min %.1f mean %.1f p50 %.1f p99 %.1f max %.1f\n"
          "send_jitter_max_us: %.1f\nfinal_axes_deg: %.4f %.4f %.4f %.4f %.4f %.4f\n",
          reason, o->cycle_ms, (unsigned long long)st->cycles, (unsigned long long)st->replies,
          (unsigned long long)st->late, (unsigned long long)st->max_consecutive_late,
          (unsigned long long)st->dropped_out, (unsigned long long)st->malformed,
          (unsigned long long)st->wrong_ipoc, st->replies ? st->lat_min_us : 0.0, mean,
          hist_percentile(st, 0.50), hist_percentile(st, 0.99), st->lat_max_us, st->send_jitter_max_us,
          pos[0], pos[1], pos[2], pos[3], pos[4], pos[5]);
  if (file != NULL) fclose(file);
}

static stats_t g_stats; /* large histogram: static storage, not stack */

int main(int argc, char ** argv)
{
  options_t o;
  const int pa = parse_args(argc, argv, &o);
  if (pa != 0) return pa > 0 ? 0 : 2;

  struct sigaction sa;
  memset(&sa, 0, sizeof(sa));
  sa.sa_handler = on_signal;
  sigaction(SIGINT, &sa, NULL);
  sigaction(SIGTERM, &sa, NULL);

  /* real-time priority if permitted; silently continue otherwise */
  struct sched_param sp;
  sp.sched_priority = 80;
  (void)sched_setscheduler(0, SCHED_FIFO, &sp);

  const int fd = socket(AF_INET, SOCK_DGRAM, 0);
  if (fd < 0) { perror("socket"); return 2; }
  struct sockaddr_in dst;
  memset(&dst, 0, sizeof(dst));
  dst.sin_family = AF_INET;
  dst.sin_port = htons((uint16_t)o.client_port);
  if (inet_pton(AF_INET, o.client_ip, &dst.sin_addr) != 1) { fprintf(stderr, "bad --client-ip\n"); return 2; }

  unsigned rng = o.seed; /* rand_r: reentrant, same reproducible sequence per --seed */
  stats_t * st = &g_stats;
  memset(st, 0, sizeof(*st));
  st->lat_min_us = 1e18;

  double pos[RSI_NUM_AXES], start[RSI_NUM_AXES], target[RSI_NUM_AXES];
  memcpy(pos, o.init, sizeof(pos));
  memcpy(start, o.init, sizeof(start));
  memcpy(target, o.init, sizeof(target));
  double delay_buf[MAX_DELAY_CYCLES][RSI_NUM_AXES];
  for (int k = 0; k < MAX_DELAY_CYCLES; ++k) memcpy(delay_buf[k], o.init, sizeof(pos));
  int delay_head = 0;

  const long cycle_ns = lround((double)o.cycle_ms * 1e6 / (1.0 + o.clock_ppm * 1e-6));
  const double dt = (double)o.cycle_ms / 1000.0;
  const double alpha = o.lag_ms > 0.0 ? dt / (o.lag_ms / 1000.0 + dt) : 1.0;
  uint64_t ipoc = 1000; /* KR C4 IPOC counts milliseconds */
  uint64_t consecutive_late = 0;
  int got_first_reply = 0;
  const char * reason = "signal";
  int exit_code = 0;

  char out[RSI_MAX_PACKET + 1];
  char in[RSI_MAX_PACKET + 1];
  struct timespec next, t_send, now;
  if (o.start_delay_s > 0.0) {  /* the operator confirms "sensor correction goes active" */
    fprintf(stderr, "kr3_rsi_sim: RSI_ON in %.1f s\n", o.start_delay_s);
    struct timespec d = {(time_t)o.start_delay_s, (long)((o.start_delay_s - floor(o.start_delay_s)) * 1e9)};
    while (!g_stop && nanosleep(&d, &d) != 0 && errno == EINTR) {
    }
  }
  clock_gettime(CLOCK_MONOTONIC, &next);
  const double t0 = ts_us(&next);

  fprintf(stderr, "kr3_rsi_sim: sending RSI state to %s:%d every %d ms (lag %.1f ms, delay %d cycles)\n",
          o.client_ip, o.client_port, o.cycle_ms, o.lag_ms, o.delay_cycles);

  while (!g_stop) {
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    if (g_stop) break;
    clock_gettime(CLOCK_MONOTONIC, &t_send);
    const double jitter = fabs(ts_us(&t_send) - ts_us(&next));
    if (jitter > st->send_jitter_max_us) st->send_jitter_max_us = jitter;
    if (o.duration_s > 0.0 && ts_us(&t_send) - t0 >= o.duration_s * 1e6) { reason = "duration"; break; }

    /* motion model: pure delay, first-order lag, speed and range limits */
    memcpy(delay_buf[delay_head], target, sizeof(target));
    const int idx = (delay_head - o.delay_cycles + MAX_DELAY_CYCLES) % MAX_DELAY_CYCLES;
    delay_head = (delay_head + 1) % MAX_DELAY_CYCLES;
    for (int j = 0; j < RSI_NUM_AXES; ++j) {
      double step = alpha * (delay_buf[idx][j] - pos[j]);
      const double vmax = kSpeed[j] * dt;
      if (step > vmax) step = vmax;
      if (step < -vmax) step = -vmax;
      pos[j] += step;
      if (pos[j] < kLower[j]) pos[j] = kLower[j];
      if (pos[j] > kUpper[j]) pos[j] = kUpper[j];
    }

    rsi_state_t s;
    memset(&s, 0, sizeof(s));
    memcpy(s.aipos, pos, sizeof(pos));
    memcpy(s.aspos, target, sizeof(target));
    s.delay = (long)st->late;
    s.ipoc = ipoc;
    const int n = rsi_build_state(out, sizeof(out), &s);
    st->cycles++;
    const int drop = o.drop_rate > 0.0 && ((double)rand_r(&rng) / (double)RAND_MAX) < o.drop_rate;
    if (drop) {
      st->dropped_out++;
    } else if (n > 0) {
      (void)sendto(fd, out, (size_t)n, 0, (struct sockaddr *)&dst, sizeof(dst));
    }

    /* wait for the reply that echoes this IPOC until the next cycle starts */
    ts_add_ns(&next, cycle_ns);
    int answered = 0;
    while (!answered && !g_stop) {
      clock_gettime(CLOCK_MONOTONIC, &now);
      const double remain_us = ts_us(&next) - ts_us(&now);
      if (remain_us <= 0.0) break;
      struct pollfd pfd = {fd, POLLIN, 0};
      const int pr = poll(&pfd, 1, (int)ceil(remain_us / 1000.0));
      if (pr <= 0) {
        if (pr < 0 && errno != EINTR) perror("poll");
        continue;
      }
      const ssize_t r = recv(fd, in, RSI_MAX_PACKET, 0);
      if (r <= 0) continue;
      clock_gettime(CLOCK_MONOTONIC, &now);
      rsi_command_t c;
      if (rsi_parse_command(in, (size_t)r, &c) != RSI_OK) { st->malformed++; continue; }
      if (c.ipoc != ipoc) { st->wrong_ipoc++; continue; } /* stale reply to an older cycle */
      answered = 1;
      got_first_reply = 1;
      st->replies++;
      const double lat = ts_us(&now) - ts_us(&t_send);
      st->lat_sum_us += lat;
      if (lat > st->lat_max_us) st->lat_max_us = lat;
      if (lat < st->lat_min_us) st->lat_min_us = lat;
      int bin = (int)(lat / HIST_BIN_US);
      if (bin < 0) bin = 0;
      if (bin > HIST_BINS) bin = HIST_BINS;
      st->hist[bin]++;
      if (c.stop) { reason = "client requested stop"; g_stop = 1; break; }
      for (int j = 0; j < RSI_NUM_AXES; ++j) {
        double ak = c.ak[j];
        if (o.corr_mon > 0.0 && fabs(ak) > o.corr_mon) {  /* AXISCORRMON: stop RSI */
          reason = "AXISCORRMON: correction above the monitored maximum";
          exit_code = 4;
          g_stop = 1;
          break;
        }
        if (o.corr_limit > 0.0) {  /* AXISCORR: limit the correction around the start position */
          if (ak > o.corr_limit) ak = o.corr_limit;
          if (ak < -o.corr_limit) ak = -o.corr_limit;
        }
        target[j] = start[j] + ak;
      }
    }

    if (got_first_reply && !answered && !g_stop) {
      st->late++;
      consecutive_late++;
      if (consecutive_late > st->max_consecutive_late) st->max_consecutive_late = consecutive_late;
      if ((o.late_total ? st->late : consecutive_late) >= (uint64_t)o.max_late) {
        reason = "RSI timeout: too many late or missing replies";
        exit_code = 3;
        break;
      }
    } else if (answered) {
      consecutive_late = 0;
    }
    ipoc += (uint64_t)o.cycle_ms;
  }

  fprintf(stderr, "kr3_rsi_sim: stopped (%s)\n", reason);
  write_stats(&o, st, reason, pos);
  close(fd);
  return exit_code;
}
