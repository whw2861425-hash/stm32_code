"""Independent offline communication checks; preserves old outputs and HEX/AXF."""
from pathlib import Path
import json
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
CASES = {
    'rx_dma': (['UART_HOST_TEST'], ['test_uart_rx_dma.c'], ['control_uart_rx']),
    'serial_fallback': (['UART_HOST_TEST', 'UART1_RX_DMA_ENABLE=0'],
        ['test_serial.c', 'stub_imu_callbacks.c'],
        ['control_uart', 'control_uart_rx', 'debug_uart', 'vofa', 'motor_telemetry']),
    'dual_uart': (['UART_HOST_TEST', 'UART1_RX_DMA_ENABLE=0'],
        ['test_dual_uart.c', 'stub_imu_callbacks.c'],
        ['control_uart', 'control_uart_rx', 'debug_uart']),
    'protocol_v2': ([], ['test_stm32_protocol.c'], ['stm32_protocol']),
    'rpi_link': (['UART_HOST_TEST', 'UART1_RX_DMA_ENABLE=0'],
        ['test_rpi_link.c'], ['rpi_link', 'stm32_protocol', 'chassis_command']),
    'rpi_actuators_disabled': (['UART_HOST_TEST', 'RPI_ACTUATORS_ENABLE=0'],
        ['test_rpi_link.c'], ['rpi_link', 'stm32_protocol', 'chassis_command']),
    'ascii_commands': ([], ['test_chassis_serial.c'], ['chassis_command', 'chassis_serial']),
}


def call(args, name):
    result = subprocess.run(args, cwd=ROOT, capture_output=True)
    (OUT / (name + '.log')).write_bytes(result.stdout + result.stderr)
    return {'exit_code': result.returncode, 'log': name + '.log'}


def main():
    results = {'integration': call(['pwsh', '-NoProfile', '-File', 'tests/check_project.ps1'],
                                   'integration_check')}
    for name, (defines, test_sources, modules) in CASES.items():
        executable = OUT / (name + '.exe')
        command = ['gcc', '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
                   '-ICore/Inc', '-Itests', *('-D' + value for value in defines),
                   *('tests/' + source for source in test_sources),
                   *('Core/Src/' + module + '.c' for module in modules),
                   '-lm', '-o', str(executable)]
        build = call(command, name + '_compile')
        if build['exit_code']:
            results[name] = {'compile': build}
        else:
            results[name] = {'compile': build, 'run': call([str(executable)], name)}
    results['diagnosis'] = call([sys.executable, 'tests/test_link_diagnosis.py'], 'diagnosis_tests')
    (OUT / 'check_results.json').write_text(json.dumps(results, indent=2), encoding='utf-8')
    print(json.dumps(results, indent=2))
    # Integration failure remains an overall failure, even if scoped tests pass.
    return int(any(item.get('exit_code', 0) or item.get('compile', {}).get('exit_code', 0)
                   or item.get('run', {}).get('exit_code', 0) for item in results.values()))


if __name__ == '__main__':
    sys.exit(main())
