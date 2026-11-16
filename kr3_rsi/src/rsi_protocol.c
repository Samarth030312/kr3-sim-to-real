/* KUKA RSI protocol: bounded, allocation-free parsing and formatting (see rsi_protocol.h). */
#include "kr3_rsi/rsi_protocol.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ------------------------------------------------------------------ bounded helpers */

/* First occurrence of pat[0..m) in s[0..n), or NULL. */
static const char * find_bounded(const char * s, size_t n, const char * pat)
{
  const size_t m = strlen(pat);
  if (m == 0 || m > n) {
    return NULL;
  }
  for (size_t i = 0; i + m <= n; ++i) {
    if (s[i] == pat[0] && memcmp(s + i, pat, m) == 0) {
      return s + i;
    }
  }
  return NULL;
}

static int is_space(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }

static int is_name_char(char c)
{
  return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
}

/* Parse a decimal number from exactly s[0..n) (no trailing garbage). */
static int parse_double(const char * s, size_t n, double * out)
{
  char tmp[64];
  if (n == 0 || n >= sizeof(tmp)) {
    return RSI_ERR_VALUE;
  }
  memcpy(tmp, s, n);
  tmp[n] = '\0';
  /* reject hex floats, inf, nan: only digits, sign, dot, exponent allowed */
  for (size_t i = 0; i < n; ++i) {
    const char c = tmp[i];
    if (!((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E')) {
      return RSI_ERR_VALUE;
    }
  }
  char * end = NULL;
  errno = 0;
  const double v = strtod(tmp, &end);
  if (errno != 0 || end != tmp + n || !isfinite(v) || fabs(v) > RSI_MAX_ABS_VALUE) {
    return RSI_ERR_VALUE;
  }
  *out = v;
  return RSI_OK;
}

static int parse_u64(const char * s, size_t n, uint64_t * out)
{
  while (n > 0 && is_space(*s)) {
    ++s;
    --n;
  }
  while (n > 0 && is_space(s[n - 1])) {
    --n;
  }
  if (n == 0 || n > 20) {
    return RSI_ERR_VALUE;
  }
  uint64_t v = 0;
  for (size_t i = 0; i < n; ++i) {
    if (s[i] < '0' || s[i] > '9') {
      return RSI_ERR_VALUE;
    }
    const uint64_t d = (uint64_t)(s[i] - '0');
    if (v > (UINT64_MAX - d) / 10u) {
      return RSI_ERR_VALUE;
    }
    v = v * 10u + d;
  }
  *out = v;
  return RSI_OK;
}

/*
 * Locate the empty/open tag "<name" (followed by whitespace, '/' or '>') inside s[0..n).
 * On success *attrs points just after the name and *attrs_len spans up to (excluding)
 * the closing '>' (a trailing '/' is excluded too).
 */
static int find_tag(const char * s, size_t n, const char * name, const char ** attrs, size_t * attrs_len)
{
  char open[32];
  const int k = snprintf(open, sizeof(open), "<%s", name);
  if (k <= 0 || (size_t)k >= sizeof(open)) {
    return RSI_ERR_ARG;
  }
  const char * p = s;
  size_t rem = n;
  while (rem > 0) {
    const char * hit = find_bounded(p, rem, open);
    if (hit == NULL) {
      return RSI_ERR_MISSING;
    }
    const char * after = hit + k;
    const size_t left = (size_t)(s + n - after);
    if (left == 0) {
      return RSI_ERR_MISSING;
    }
    if (is_space(*after) || *after == '/' || *after == '>') {
      const char * gt = memchr(after, '>', left);
      if (gt == NULL) {
        return RSI_ERR_MISSING;  /* unterminated tag */
      }
      const char * end = gt;
      if (end > after && end[-1] == '/') {
        --end;
      }
      *attrs = after;
      *attrs_len = (size_t)(end - after);
      return RSI_OK;
    }
    /* e.g. "<AKx": keep searching after this hit */
    rem = (size_t)(s + n - (hit + 1));
    p = hit + 1;
  }
  return RSI_ERR_MISSING;
}

/* Value of attribute `name` within an attribute span. Order and whitespace are free. */
static int find_attr(const char * a, size_t n, const char * name, double * out)
{
  const size_t m = strlen(name);
  size_t i = 0;
  while (i < n) {
    while (i < n && is_space(a[i])) {
      ++i;
    }
    const size_t name_start = i;
    while (i < n && is_name_char(a[i])) {
      ++i;
    }
    const size_t name_len = i - name_start;
    while (i < n && is_space(a[i])) {
      ++i;
    }
    if (name_len == 0 || i >= n || a[i] != '=') {
      return RSI_ERR_MISSING;  /* malformed attribute list */
    }
    ++i;
    while (i < n && is_space(a[i])) {
      ++i;
    }
    if (i >= n || (a[i] != '"' && a[i] != '\'')) {
      return RSI_ERR_MISSING;
    }
    const char quote = a[i++];
    const size_t v_start = i;
    while (i < n && a[i] != quote) {
      ++i;
    }
    if (i >= n) {
      return RSI_ERR_MISSING;  /* unterminated value */
    }
    const size_t v_len = i - v_start;
    ++i;
    if (name_len == m && memcmp(a + name_start, name, m) == 0) {
      return parse_double(a + v_start, v_len, out);
    }
  }
  return RSI_ERR_MISSING;
}

static int parse_axes(const char * s, size_t n, const char * tag, const char * const names[RSI_NUM_AXES],
                      double out[RSI_NUM_AXES])
{
  const char * attrs = NULL;
  size_t attrs_len = 0;
  int rc = find_tag(s, n, tag, &attrs, &attrs_len);
  if (rc != RSI_OK) {
    return rc;
  }
  double tmp[RSI_NUM_AXES];
  for (int i = 0; i < RSI_NUM_AXES; ++i) {
    rc = find_attr(attrs, attrs_len, names[i], &tmp[i]);
    if (rc != RSI_OK) {
      return rc;
    }
  }
  memcpy(out, tmp, sizeof(tmp));
  return RSI_OK;
}

/* Text between <name> and </name>. */
static int element_text(const char * s, size_t n, const char * name, const char ** text, size_t * text_len)
{
  char open[32], close[32];
  const int ko = snprintf(open, sizeof(open), "<%s>", name);
  const int kc = snprintf(close, sizeof(close), "</%s>", name);
  if (ko <= 0 || kc <= 0 || (size_t)ko >= sizeof(open) || (size_t)kc >= sizeof(close)) {
    return RSI_ERR_ARG;
  }
  const char * a = find_bounded(s, n, open);
  if (a == NULL) {
    return RSI_ERR_MISSING;
  }
  a += ko;
  const char * b = find_bounded(a, (size_t)(s + n - a), close);
  if (b == NULL) {
    return RSI_ERR_MISSING;
  }
  *text = a;
  *text_len = (size_t)(b - a);
  return RSI_OK;
}

/* Root element <root ...> ... </root> must be present and terminated. Returns the inner span. */
static int root_span(const char * buf, size_t len, const char * root, const char ** inner, size_t * inner_len)
{
  if (buf == NULL || len == 0) {
    return RSI_ERR_ARG;
  }
  if (len > RSI_MAX_PACKET) {
    return RSI_ERR_TOO_LONG;
  }
  const char * attrs = NULL;
  size_t attrs_len = 0;
  if (find_tag(buf, len, root, &attrs, &attrs_len) != RSI_OK) {
    return RSI_ERR_ROOT;
  }
  const char * body = memchr(attrs, '>', (size_t)(buf + len - attrs));
  if (body == NULL) {
    return RSI_ERR_ROOT;
  }
  ++body;
  char close[32];
  const int kc = snprintf(close, sizeof(close), "</%s>", root);
  const char * end = find_bounded(body, (size_t)(buf + len - body), close);
  if (end == NULL) {
    return RSI_ERR_ROOT;  /* truncated packet */
  }
  *inner = body;
  *inner_len = (size_t)(end - body);
  (void)kc;
  return RSI_OK;
}

static const char * const kAxisNames[RSI_NUM_AXES] = {"A1", "A2", "A3", "A4", "A5", "A6"};
static const char * const kCartNames[RSI_NUM_AXES] = {"X", "Y", "Z", "A", "B", "C"};

/* ------------------------------------------------------------------ public API */

int rsi_parse_state(const char * buf, size_t len, rsi_state_t * out)
{
  if (out == NULL) {
    return RSI_ERR_ARG;
  }
  const char * in = NULL;
  size_t n = 0;
  int rc = root_span(buf, len, "Rob", &in, &n);
  if (rc != RSI_OK) {
    return rc;
  }
  rsi_state_t s;
  memset(&s, 0, sizeof(s));

  rc = parse_axes(in, n, "AIPos", kAxisNames, s.aipos);
  if (rc != RSI_OK) {
    return rc;
  }
  s.present |= RSI_HAS_AIPOS;

  const char * t = NULL;
  size_t tl = 0;
  rc = element_text(in, n, "IPOC", &t, &tl);
  if (rc != RSI_OK) {
    return rc;
  }
  rc = parse_u64(t, tl, &s.ipoc);
  if (rc != RSI_OK) {
    return rc;
  }
  s.present |= RSI_HAS_IPOC;

  /* optional fields: absent is fine, present-but-corrupt is an error */
  rc = parse_axes(in, n, "ASPos", kAxisNames, s.aspos);
  if (rc == RSI_OK) {
    s.present |= RSI_HAS_ASPOS;
  } else if (rc != RSI_ERR_MISSING) {
    return rc;
  }
  rc = parse_axes(in, n, "RIst", kCartNames, s.rist);
  if (rc == RSI_OK) {
    s.present |= RSI_HAS_RIST;
  } else if (rc != RSI_ERR_MISSING) {
    return rc;
  }
  rc = parse_axes(in, n, "RSol", kCartNames, s.rsol);
  if (rc == RSI_OK) {
    s.present |= RSI_HAS_RSOL;
  } else if (rc != RSI_ERR_MISSING) {
    return rc;
  }
  const char * attrs = NULL;
  size_t al = 0;
  if (find_tag(in, n, "Delay", &attrs, &al) == RSI_OK) {
    double d = 0.0;
    rc = find_attr(attrs, al, "D", &d);
    if (rc != RSI_OK) {
      return rc;
    }
    s.delay = (long)d;
    s.present |= RSI_HAS_DELAY;
  }
  *out = s;
  return RSI_OK;
}

int rsi_build_command(char * buf, size_t cap, const char * sen_type, const rsi_command_t * c)
{
  if (buf == NULL || c == NULL || cap == 0) {
    return RSI_ERR_ARG;
  }
  const char * type = (sen_type != NULL && sen_type[0] != '\0') ? sen_type : "ImFree";
  for (int i = 0; i < RSI_NUM_AXES; ++i) {
    if (!isfinite(c->ak[i]) || fabs(c->ak[i]) > RSI_MAX_ABS_VALUE) {
      return RSI_ERR_VALUE;
    }
  }
  char stop[24] = "";
  if (c->stop >= 0) {
    snprintf(stop, sizeof(stop), "<Stop>%d</Stop>", c->stop > 0 ? 1 : 0);
  }
  const int k = snprintf(buf, cap,
                         "<Sen Type=\"%s\">%s"
                         "<AK A1=\"%.4f\" A2=\"%.4f\" A3=\"%.4f\" A4=\"%.4f\" A5=\"%.4f\" A6=\"%.4f\"/>"
                         "<IPOC>%llu</IPOC></Sen>",
                         type, stop, c->ak[0], c->ak[1], c->ak[2], c->ak[3], c->ak[4],
                         c->ak[5], (unsigned long long)c->ipoc);
  if (k < 0 || (size_t)k >= cap) {
    return RSI_ERR_ARG;
  }
  return k;
}

int rsi_build_state(char * buf, size_t cap, const rsi_state_t * s)
{
  if (buf == NULL || s == NULL || cap == 0) {
    return RSI_ERR_ARG;
  }
  const double * r = s->rist;
  const double * q = s->rsol;
  const double * a = s->aipos;
  const double * b = s->aspos;
  const int k = snprintf(
    buf, cap,
    "<Rob Type=\"KUKA\">"
    "<RIst X=\"%.4f\" Y=\"%.4f\" Z=\"%.4f\" A=\"%.4f\" B=\"%.4f\" C=\"%.4f\"/>"
    "<RSol X=\"%.4f\" Y=\"%.4f\" Z=\"%.4f\" A=\"%.4f\" B=\"%.4f\" C=\"%.4f\"/>"
    "<AIPos A1=\"%.4f\" A2=\"%.4f\" A3=\"%.4f\" A4=\"%.4f\" A5=\"%.4f\" A6=\"%.4f\"/>"
    "<ASPos A1=\"%.4f\" A2=\"%.4f\" A3=\"%.4f\" A4=\"%.4f\" A5=\"%.4f\" A6=\"%.4f\"/>"
    "<Delay D=\"%ld\"/><IPOC>%llu</IPOC></Rob>",
    r[0], r[1], r[2], r[3], r[4], r[5], q[0], q[1], q[2], q[3], q[4], q[5],
    a[0], a[1], a[2], a[3], a[4], a[5], b[0], b[1], b[2], b[3], b[4], b[5],
    s->delay, (unsigned long long)s->ipoc);
  if (k < 0 || (size_t)k >= cap) {
    return RSI_ERR_ARG;
  }
  return k;
}

int rsi_parse_command(const char * buf, size_t len, rsi_command_t * out)
{
  if (out == NULL) {
    return RSI_ERR_ARG;
  }
  const char * in = NULL;
  size_t n = 0;
  int rc = root_span(buf, len, "Sen", &in, &n);
  if (rc != RSI_OK) {
    return rc;
  }
  rsi_command_t c;
  memset(&c, 0, sizeof(c));
  rc = parse_axes(in, n, "AK", kAxisNames, c.ak);
  if (rc != RSI_OK) {
    return rc;
  }
  const char * t = NULL;
  size_t tl = 0;
  rc = element_text(in, n, "IPOC", &t, &tl);
  if (rc != RSI_OK) {
    return rc;
  }
  rc = parse_u64(t, tl, &c.ipoc);
  if (rc != RSI_OK) {
    return rc;
  }
  if (element_text(in, n, "Stop", &t, &tl) == RSI_OK) {
    uint64_t v = 0;
    rc = parse_u64(t, tl, &v);
    if (rc != RSI_OK || v > 1) {
      return RSI_ERR_VALUE;
    }
    c.stop = (int)v;
  }
  *out = c;
  return RSI_OK;
}

const char * rsi_strerror(int code)
{
  switch (code) {
    case RSI_OK: return "ok";
    case RSI_ERR_ARG: return "invalid argument";
    case RSI_ERR_ROOT: return "missing or unterminated root element";
    case RSI_ERR_MISSING: return "required element or attribute missing";
    case RSI_ERR_VALUE: return "invalid or out-of-range number";
    case RSI_ERR_TOO_LONG: return "packet too long";
    default: return "unknown error";
  }
}
