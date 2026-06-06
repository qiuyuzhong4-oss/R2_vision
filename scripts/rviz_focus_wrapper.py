#!/usr/bin/env python3
"""
rviz_focus_wrapper.py
Launches RViz and then forces the window to receive focus.
"""

import subprocess
import sys
import time


def wait_for_rviz_window(pid=None, timeout=10):
    """Wait for RViz window to appear and return its window ID."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            cmd = ['xdotool', 'search', '--pid', str(pid)] if pid else ['xdotool', 'search', '--class', 'rviz2']
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=2)
            wins = [w for w in result.stdout.strip().split('\n') if w]
            if wins:
                return wins[0]
        except (FileNotFoundError, subprocess.TimeoutExpired):
            pass
        time.sleep(0.5)
    return None


def focus_rviz_window(pid=None):
    """Try multiple methods to focus the RViz window."""
    wid = wait_for_rviz_window(pid=pid)
    if not wid and pid:
        wid = wait_for_rviz_window()
    if not wid:
        print("[rviz_wrapper] RViz window not found, cannot focus")
        return

    print(f"[rviz_wrapper] Found RViz window: {wid}")

    # Method 1: xdotool windowfocus + windowraise (tried multiple times)
    for attempt in range(3):
        try:
            subprocess.run(['xdotool', 'windowfocus', wid], capture_output=True, timeout=2)
            subprocess.run(['xdotool', 'windowraise', wid], capture_output=True, timeout=2)
            subprocess.run(['xdotool', 'windowactivate', wid], capture_output=True, timeout=2)
            time.sleep(0.3)
        except (FileNotFoundError, subprocess.TimeoutExpired):
            pass

    # Method 2: wmctrl -x -a
    try:
        subprocess.run(
            ['wmctrl', '-x', '-a', 'RViz2'],
            capture_output=True, timeout=2
        )
    except (FileNotFoundError, subprocess.TimeoutExpired):
        pass

    # Method 3: xdotool set window property to demand attention + then activate
    try:
        subprocess.run(
            ['xdotool', 'set_window', '--urgent', wid, 'on'],
            capture_output=True, timeout=2
        )
        time.sleep(0.2)
        subprocess.run(
            ['xdotool', 'windowactivate', wid],
            capture_output=True, timeout=2
        )
    except (FileNotFoundError, subprocess.TimeoutExpired):
        pass

    # Verify: check if window has focus
    try:
        result = subprocess.run(
            ['xdotool', 'getactivewindow'],
            capture_output=True, text=True, timeout=2
        )
        active = result.stdout.strip()
        if active == wid:
            print(f"[rviz_wrapper] Focus confirmed on window {wid}")
        else:
            print(f"[rviz_wrapper] Focus attempt done, active window is {active}")
    except (FileNotFoundError, subprocess.TimeoutExpired):
        pass

    # Method 4: GNOME-specific: send activate via dbus
    try:
        subprocess.run(
            ['gdbus', 'call', '--session',
             '--dest', 'org.gnome.Shell',
             '--object-path', '/org/gnome/Shell',
             '--method', 'org.gnome.Shell.Eval',
             'Main.activateWindow(global.display.get_window_actors().find(w => w.meta_window.get_id()==%s)?.meta_window)' % wid],
            capture_output=True, timeout=3
        )
    except (FileNotFoundError, subprocess.TimeoutExpired):
        pass

    print("[rviz_wrapper] Focus methods applied")


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print("Usage: rviz_focus_wrapper.py <rviz_args...>")
        sys.exit(1)

    rviz_args = sys.argv[1:]

    # Build rviz2 command
    rviz_cmd = ['rviz2'] + rviz_args

    print(f"[rviz_wrapper] Launching: {' '.join(rviz_cmd)}")
    proc = subprocess.Popen(rviz_cmd)

    # Try to focus the window (with small initial delay)
    time.sleep(2.0)
    focus_rviz_window(pid=proc.pid)

    sys.exit(proc.wait())
