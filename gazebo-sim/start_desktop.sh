#!/bin/bash
set -e

# Clean stale X11 lock files on container restart
rm -f /tmp/.X1-lock /tmp/.X11-unix/X1

# Start virtual X11 display (1600x900)
Xvfb :1 -screen 0 1600x900x24 &
sleep 1

# Lightweight window manager
fluxbox &
sleep 1

# VNC + noVNC web server (accessible at http://localhost:6080/vnc.html)
x11vnc -display :1 -nopw -forever -shared -rfbport 5900 -quiet &
websockify --web=/usr/share/novnc/ 6080 localhost:5900 &

echo "============================================================"
echo " LIMO PRO ROS 2 Foxy + Gazebo 11 Desktop ready!"
echo " Open in browser: http://localhost:6080/vnc.html"
echo "============================================================"

# Keep container alive
tail -f /dev/null
