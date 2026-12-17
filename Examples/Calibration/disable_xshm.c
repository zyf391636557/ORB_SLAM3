/*
 * Containers often have a different IPC namespace from the host X server.
 * XShmAttach then fails with BadAccess and GTK terminates the process.
 * Preload this tiny shim only for GUI clients in that situation; it tells
 * Xlib to use its ordinary (non-MIT-SHM) image transfer path instead.
 */
#include <X11/Xlib.h>
#include <X11/extensions/XShm.h>

Bool XShmQueryExtension(Display *display)
{
    (void)display;
    return False;
}

Status XShmQueryVersion(Display *display, int *major, int *minor, Bool *pixmaps)
{
    (void)display;
    (void)major;
    (void)minor;
    (void)pixmaps;
    return 0;
}