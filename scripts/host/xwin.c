/* xwin - minimal X11 window helper for recording simulation runs (host side, needs only libX11).
 *   xwin find <title-substring> [class]  id of the first top-level window whose title contains the
 *                                        substring (and whose WM_CLASS res_name equals class)
 *   xwin raise <id>                      activate (raise + focus) the window
 *   xwin minimize <id>                   iconify it
 *   xwin place <id> <x> <y> <w> <h>      un-maximize, move and resize, then activate
 * Build: cc -O2 -Wall -o xwin xwin.c -lX11 (scripts/record_run.sh builds it on first use).
 * Requests go through the window manager (EWMH), so GNOME honours them. */
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* title: _NET_WM_NAME (UTF-8, what GNOME shows), else the legacy WM_NAME */
static int title_contains(Display * d, Window w, const char * title)
{
  Atom type;
  int format;
  unsigned long n = 0, after = 0;
  unsigned char * p = NULL;
  int hit = 0;
  if (XGetWindowProperty(d, w, XInternAtom(d, "_NET_WM_NAME", False), 0, 1024, False,
                         XInternAtom(d, "UTF8_STRING", False), &type, &format, &n, &after, &p) == Success && p) {
    hit = n > 0 && strstr((const char *)p, title) != NULL;
    XFree(p);
    if (n > 0) return hit;
  }
  char * name = NULL;
  if (XFetchName(d, w, &name) && name) {
    hit = strstr(name, title) != NULL;
    XFree(name);
  }
  return hit;
}

static int matches(Display * d, Window w, const char * title, const char * cls)
{
  int hit = title_contains(d, w, title);
  if (hit && cls) {
    XClassHint h;
    hit = 0;
    if (XGetClassHint(d, w, &h)) {
      hit = h.res_name && strcmp(h.res_name, cls) == 0;
      if (h.res_name) XFree(h.res_name);
      if (h.res_class) XFree(h.res_class);
    }
  }
  return hit;
}

static int viewable(Display * d, Window w)
{
  XWindowAttributes a;
  return XGetWindowAttributes(d, w, &a) && a.map_state == IsViewable && a.width > 50 && a.height > 50;
}

static Window find(Display * d, Window w, const char * title, const char * cls)
{
  if (matches(d, w, title, cls) && viewable(d, w)) return w;
  Window r, p, *c = NULL;
  unsigned int k = 0;
  if (!XQueryTree(d, w, &r, &p, &c, &k)) return 0;
  Window f = 0;
  for (unsigned int i = 0; i < k && !f; ++i) f = find(d, c[i], title, cls);
  if (c) XFree(c);
  return f;
}

static void wm_message(Display * d, Window w, const char * type, long l0, long l1, long l2, long l3, long l4)
{
  XEvent e;
  memset(&e, 0, sizeof e);
  e.xclient.type = ClientMessage;
  e.xclient.window = w;
  e.xclient.format = 32;
  e.xclient.message_type = XInternAtom(d, type, False);
  e.xclient.data.l[0] = l0;
  e.xclient.data.l[1] = l1;
  e.xclient.data.l[2] = l2;
  e.xclient.data.l[3] = l3;
  e.xclient.data.l[4] = l4;
  XSendEvent(d, DefaultRootWindow(d), False, SubstructureRedirectMask | SubstructureNotifyMask, &e);
}

int main(int argc, char ** argv)
{
  if (argc < 3) {
    fprintf(stderr, "usage: xwin find <title> [class] | raise <id> | minimize <id> | place <id> x y w h\n");
    return 2;
  }
  Display * d = XOpenDisplay(NULL);
  if (!d) {
    fprintf(stderr, "xwin: cannot open display\n");
    return 1;
  }
  int rc = 0;
  if (strcmp(argv[1], "find") == 0) {
    const Window w = find(d, DefaultRootWindow(d), argv[2], argc > 3 ? argv[3] : NULL);
    if (w) printf("0x%lx\n", w); else rc = 1;
  } else {
    const Window w = strtoul(argv[2], NULL, 16);
    if (strcmp(argv[1], "minimize") == 0) {
      XIconifyWindow(d, w, DefaultScreen(d));
    } else if (strcmp(argv[1], "raise") == 0) {
      wm_message(d, w, "_NET_ACTIVE_WINDOW", 2, CurrentTime, 0, 0, 0);
      XMapRaised(d, w);
    } else if (strcmp(argv[1], "place") == 0 && argc > 6) {
      const long rm = 0;  /* _NET_WM_STATE_REMOVE */
      wm_message(d, w, "_NET_WM_STATE", rm, (long)XInternAtom(d, "_NET_WM_STATE_MAXIMIZED_VERT", False),
                 (long)XInternAtom(d, "_NET_WM_STATE_MAXIMIZED_HORZ", False), 1, 0);
      /* gravity static (10 << 0 would be explicit); flags: x, y, width, height given; source = pager */
      wm_message(d, w, "_NET_MOVERESIZE_WINDOW", 1 | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (2 << 12),
                 atol(argv[3]), atol(argv[4]), atol(argv[5]), atol(argv[6]));
      wm_message(d, w, "_NET_ACTIVE_WINDOW", 2, CurrentTime, 0, 0, 0);
    } else {
      fprintf(stderr, "xwin: unknown command %s\n", argv[1]);
      rc = 2;
    }
  }
  XFlush(d);
  XCloseDisplay(d);
  return rc;
}
