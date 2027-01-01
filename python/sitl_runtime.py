"""Local PX4 v1.18 instance 0. Only edit the run's private rc files."""
import shutil
import subprocess


GCS = 'mavlink start -x -u $udp_gcs_port_local -r 4000000 -f $mavlink_network_interface_arg'
RELAY = 14559
X500_MOTOR_LOG_HZ = 50


def configure_motor_logging(etc):
    """PX4 v1.18 reads this after SDLOG_PROFILE, updating matching subscriptions."""
    path = etc / 'logging/logger_topics.txt'
    path.parent.mkdir(exist_ok=True)
    # The private etc tree can already contain additional logger topics. Only
    # change the interval for the two instance-0 motor streams, in milliseconds.
    with path.open('a', encoding='utf-8') as log:
        log.write('\n# KestrelSim X500 replay: topic, interval_ms, instance\n')
        for name in ('actuator_motors', 'actuator_outputs'):
            log.write(f'{name} {1000 // X500_MOTOR_LOG_HZ} 0\n')


def relay_rc(rc):
    lines = rc.read_text().splitlines(keepends=True)
    matches = [i for i, line in enumerate(lines) if line.strip() == GCS]
    if len(matches) != 1:
        raise ValueError(f"Unexpected PX4 1.18 GCS link in {rc}; cannot enable diagnostics")
    # Pin the partner so another UDP sender cannot redirect GCS telemetry.
    lines[matches[0]] = GCS.replace(' $mavlink_network_interface_arg', f' -t 127.0.0.1 -o {RELAY}') + '\n'
    return ''.join(lines)


def prepare_px4(build, out, env):
    etc = out.resolve() / 'etc'
    shutil.copytree(build / 'etc', etc)
    rc = etc / 'init.d-posix/px4-rc.mavlinksim'
    rc.write_text(rc.read_text().replace('EKF2_MULTI_IMU 3', 'EKF2_MULTI_IMU 0')
                  .replace('SENS_IMU_MODE 0', 'SENS_IMU_MODE 1'))
    if env.get('PX4_SYS_AUTOSTART') == '4001':
        configure_motor_logging(etc)
    if 'KESTREL_SITL_DIAGNOSTICS' in env:
        rc = etc / 'init.d-posix/px4-rc.mavlink'
        rc.write_text(relay_rc(rc))
        for key in ('PX4_NET_INTERFACE', 'PX4_SIM_HOST_ADDR', 'PX4_SIM_HOSTNAME', 'PX4_SIM_MODEL'):
            env.pop(key, None)
    return etc


def terminate(proc):
    """Call only with our own Popen handle. Never look up a process by name."""
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(4)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
