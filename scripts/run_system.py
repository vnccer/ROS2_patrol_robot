#!/usr/bin/env python3
"""Run launch in its own session and stop active navigation before SIGINT."""
import fcntl
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

PATROL_NODE_NAMES = frozenset({
    'lightweight_sim',
    'mission_manager',
    'velocity_guard',
    'scene_visualizer',
    'lifecycle_manager_patrol',
})
NON_NODE_TOOLS = frozenset({
    'bash',
    'sh',
    'zsh',
    'grep',
    'egrep',
    'fgrep',
    'rg',
    'pgrep',
    'pkill',
    'ps',
    'cat',
    'less',
    'tail',
    'head',
    'vim',
    'vi',
    'nano',
})
CLEANUP_PATTERN = (
    'patrol_bringup|lightweight_sim|mission_manager|velocity_guard|'
    'scene_visualizer|bt_navigator|controller_server|planner_server|'
    'smoother_server|behavior_server|velocity_smoother|map_server|'
    'lifecycle_manager|rviz2'
)


def current_domain_id():
    return os.environ.get('ROS_DOMAIN_ID', '0').strip() or '0'


def lock_path(domain_id=None):
    domain = re.sub(r'[^A-Za-z0-9_.-]', '_', domain_id or current_domain_id())
    return Path(f'/tmp/patrol_robot_{os.getuid()}_domain_{domain}.lock')


def acquire_instance_lock(domain_id=None):
    """Acquire a non-blocking advisory lock so only one supervisor runs per ROS domain."""
    path = lock_path(domain_id)
    fd = os.open(path, os.O_CREAT | os.O_RDWR, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        holder = ''
        try:
            holder = os.pread(fd, 64, 0).decode('utf-8', errors='ignore').strip()
        except OSError:
            pass
        os.close(fd)
        return None, holder
    os.ftruncate(fd, 0)
    os.pwrite(fd, f'{os.getpid()}\n'.encode('ascii'), 0)
    return fd, ''


def match_patrol_node(argv):
    """Return a readable node label if argv belongs to a running patrol system node."""
    if not argv:
        return None
    exe = Path(argv[0]).name
    if exe in NON_NODE_TOOLS:
        return None
    if (
        'patrol_bringup' in argv
        and 'system.launch.py' in argv
        and (exe == 'ros2' or exe.startswith('python'))
    ):
        return 'patrol_bringup/system.launch.py'
    if '--ros-args' in argv:
        for arg in argv:
            if arg.startswith('__node:='):
                node_name = arg.split(':=', 1)[1]
                if node_name in PATROL_NODE_NAMES:
                    return node_name
    if exe in PATROL_NODE_NAMES:
        return exe
    if exe.startswith('python') and len(argv) >= 2:
        script_name = Path(argv[1]).name
        if script_name in PATROL_NODE_NAMES:
            return script_name
    return None


def _proc_domain_id(proc_dir):
    try:
        raw = (proc_dir / 'environ').read_bytes()
    except OSError:
        return None
    for entry in raw.split(b'\0'):
        if entry.startswith(b'ROS_DOMAIN_ID='):
            return entry.split(b'=', 1)[1].decode('utf-8', errors='ignore').strip() or '0'
    return '0'


def find_existing_patrol_processes(domain_id=None, ignore_pids=None):
    """Inspect /proc for stray patrol nodes owned by this user on the same ROS domain."""
    proc_root = Path('/proc')
    if not proc_root.is_dir():
        return []
    target_domain = domain_id or current_domain_id()
    uid = os.getuid()
    ignored = {os.getpid(), os.getppid()}
    if ignore_pids:
        ignored.update(ignore_pids)

    found = []
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid in ignored:
            continue
        try:
            if entry.stat().st_uid != uid:
                continue
            stat_text = (entry / 'stat').read_text(encoding='utf-8', errors='ignore')
            rparen = stat_text.rfind(')')
            if rparen != -1:
                state = stat_text[rparen + 2:rparen + 3]
                if state == 'Z':
                    continue
            raw_cmd = (entry / 'cmdline').read_bytes()
        except OSError:
            continue
        if not raw_cmd:
            continue
        argv = [part.decode('utf-8', errors='ignore') for part in raw_cmd.split(b'\0') if part]
        label = match_patrol_node(argv)
        if not label:
            continue
        proc_domain = _proc_domain_id(entry)
        if proc_domain is not None and proc_domain != target_domain:
            continue
        found.append((pid, label))
    return sorted(found)


def process_group_alive(pgid):
    """Return True if any non-zombie process still belongs to process group pgid."""
    if pgid is None or pgid <= 0:
        return False
    proc_root = Path('/proc')
    if proc_root.is_dir():
        target = str(pgid)
        for entry in proc_root.iterdir():
            if not entry.name.isdigit():
                continue
            try:
                stat_text = (entry / 'stat').read_text(encoding='utf-8', errors='ignore')
            except OSError:
                continue
            rparen = stat_text.rfind(')')
            if rparen == -1:
                continue
            fields = stat_text[rparen + 2:].split()
            if len(fields) >= 3 and fields[0] not in ('Z', 'X') and fields[2] == target:
                return True
        return False
    try:
        os.killpg(pgid, 0)
        return True
    except ProcessLookupError:
        return False
    except PermissionError:
        return True


def wait_process_group_exit(process, pgid, timeout):
    deadline = time.monotonic() + max(0.0, timeout)
    while True:
        if process is not None and process.poll() is None:
            alive = True
        else:
            alive = process_group_alive(pgid)
        if not alive:
            return True
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            return False
        time.sleep(min(0.05, remaining))


def send_process_group_signal(pgid, sig):
    if pgid is None or pgid <= 0:
        return
    try:
        os.killpg(pgid, sig)
    except ProcessLookupError:
        pass


def cleanup_process_group(process, pgid, grace_timeout=0.0, term_timeout=5.0, kill_timeout=2.0):
    """Ensure ros2 launch and every descendant in its process group have exited."""
    if pgid is None:
        return True
    if grace_timeout > 0.0 and wait_process_group_exit(process, pgid, grace_timeout):
        return True
    if wait_process_group_exit(process, pgid, 0.0):
        return True

    print('[patrol] Remaining processes in launch group; sending SIGTERM.', flush=True)
    send_process_group_signal(pgid, signal.SIGTERM)
    if wait_process_group_exit(process, pgid, term_timeout):
        return True

    print('[patrol] Processes still alive; sending SIGKILL.', flush=True)
    send_process_group_signal(pgid, signal.SIGKILL)
    if process is not None and process.poll() is None:
        try:
            process.wait(timeout=kill_timeout)
        except subprocess.TimeoutExpired:
            pass
    return wait_process_group_exit(process, pgid, kill_timeout)


def shutdown_ros():
    # Run in a short-lived helper so even failed ROS discovery has a deadline.
    import rclpy
    from nav2_msgs.srv import ManageLifecycleNodes
    from std_srvs.srv import Trigger

    rclpy.init(args=[])
    node = rclpy.create_node('patrol_shutdown')

    def call(service_type, name, request, timeout, retry=False):
        client = node.create_client(service_type, name)
        deadline = time.monotonic() + timeout
        try:
            if not client.wait_for_service(timeout_sec=2.):
                print(f'[patrol] Shutdown: {name} unavailable.', flush=True)
                return False
            while time.monotonic() < deadline:
                future = client.call_async(request)
                rclpy.spin_until_future_complete(
                    node, future, timeout_sec=max(0., deadline - time.monotonic()))
                if not future.done() or future.result() is None:
                    break
                if future.result().success:
                    return True
                if not retry:
                    print(f'[patrol] Shutdown: {name} rejected the request.', flush=True)
                    return False
                rclpy.spin_once(node, timeout_sec=.05)
            print(f'[patrol] Shutdown: {name} timed out.', flush=True)
            return False
        finally:
            node.destroy_client(client)

    try:
        # The manager reports ready only after the old action has a terminal
        # result. Keep Nav2 and the motion watchdog running until then.
        paused = call(Trigger, 'patrol/prepare_shutdown', Trigger.Request(), 5., retry=True)
        shutdown = ManageLifecycleNodes.Request()
        shutdown.command = ManageLifecycleNodes.Request.SHUTDOWN
        # Nav2's manager stops its nodes in reverse dependency order: the BT
        # cancels FollowPath while the controller and their contexts still live.
        stopped = call(ManageLifecycleNodes,
                       'lifecycle_manager_patrol/manage_nodes', shutdown, 10.)
        return 0 if paused and stopped else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def supervise(
    arguments,
    launch_cmd=None,
    shutdown_cmd=None,
    check_existing=True,
    sigint_timeout=15.0,
    grace_timeout=1.5,
    term_timeout=5.0,
):
    domain = current_domain_id()
    lock_fd, holder_pid = acquire_instance_lock(domain)
    if lock_fd is None:
        holder_info = f'PID {holder_pid}, ' if holder_pid else ''
        print(
            f'[patrol] Already running ({holder_info}ROS_DOMAIN_ID={domain}). '
            'Stop the existing instance first.',
            file=sys.stderr,
            flush=True,
        )
        return 1

    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    handled_signals = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
    previous = {}
    process = None
    pgid = None
    try:
        if check_existing:
            existing = find_existing_patrol_processes(domain)
            if existing:
                print(
                    f'[patrol] Found existing patrol processes on ROS_DOMAIN_ID={domain}:',
                    file=sys.stderr,
                    flush=True,
                )
                for pid, label in existing:
                    print(f'  - PID {pid}: {label}', file=sys.stderr, flush=True)
                print(
                    '[patrol] Stop them first before starting a new instance:\n'
                    f'  pkill -f "{CLEANUP_PATTERN}"',
                    file=sys.stderr,
                    flush=True,
                )
                return 1

        previous = {sig: signal.signal(sig, request_stop) for sig in handled_signals}

        cmd = launch_cmd or ['ros2', 'launch', 'patrol_bringup', 'system.launch.py', *arguments]
        # Terminal Ctrl+C / close (SIGHUP) reaches this supervisor first, rather
        # than shutting down every ROS context while actions are still running.
        process = subprocess.Popen(cmd, start_new_session=True)
        pgid = process.pid
        while not stopping:
            try:
                return process.wait(timeout=.2)
            except subprocess.TimeoutExpired:
                pass

        print('\n[patrol] Stopping patrol and shutting down Nav2...', flush=True)
        helper_cmd = shutdown_cmd or [sys.executable, str(Path(__file__).resolve()), '--shutdown']
        try:
            result = subprocess.run(
                helper_cmd,
                start_new_session=True, timeout=20., check=False)
            if result.returncode:
                print('[patrol] Graceful stop incomplete; stopping launch.', flush=True)
        except (OSError, subprocess.TimeoutExpired) as error:
            print(f'[patrol] Graceful stop incomplete: {error}', flush=True)

        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            result = process.wait(timeout=sigint_timeout)
        except subprocess.TimeoutExpired:
            print('[patrol] Launch did not exit; terminating process group.', flush=True)
            cleanup_process_group(process, pgid, grace_timeout=0.0, term_timeout=term_timeout)
            pgid = None
            return 1

        # Wait briefly for children (e.g. velocity_guard final stop Twist) to finish
        # exiting cleanly before escalating to the whole process group.
        cleanup_process_group(process, pgid, grace_timeout=grace_timeout, term_timeout=term_timeout)
        pgid = None
        return 0 if result in (0, -signal.SIGINT) else result
    finally:
        try:
            if pgid is not None:
                cleanup_process_group(
                    process, pgid, grace_timeout=grace_timeout, term_timeout=term_timeout)
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)
            os.close(lock_fd)


if __name__ == '__main__':
    if sys.argv[1:] == ['--shutdown']:
        sys.exit(shutdown_ros())
    sys.exit(supervise(sys.argv[1:]))
