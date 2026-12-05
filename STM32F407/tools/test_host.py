"""Host simulations of application, USART6 framing and DAC wire transfers.
Usage: python tools/test_host.py [path/to/gcc.exe]
No board, UART port or F103 source tree is needed.
"""
from pathlib import Path
import re
import subprocess
import sys

root = Path(__file__).resolve().parents[1]
out = root / 'Output/host_tests'
out.mkdir(parents=True, exist_ok=True)
gcc = sys.argv[1] if len(sys.argv) > 1 else 'D:/Sofwarwe/Tool/ClionWithSTM32/STM32/MinGW/bin/gcc.exe'
source = (root / 'Core/Src/MS41908.c').read_text(encoding='utf-8')
functions = []
functions_to_extract = [
    ('esp_err_t ', 'ms41908m_read_reg'), ('esp_err_t ', 'ms41908m_iris_closed_loop_init'),
    ('esp_err_t ', 'ms41908m_iris_get_adc'), ('esp_err_t ', 'ms41908m_motor_set_pwm'),
    ('static uint8_t ', 'motor_addr'), ('static uint16_t ', 'motor_cache'),
    ('static int ', 'valid_motor'), ('esp_err_t ', 'ms41908m_motor_stop'),
    ('esp_err_t ', 'ms41908m_motor_set_enable'), ('esp_err_t ', 'ms41908m_motor_set_period'),
    ('esp_err_t ', 'ms41908m_motor_move_steps'), ('esp_err_t ', 'ms41908m_led_set'),
]
for prefix, name in functions_to_extract:
    start = source.index(prefix + name + '(')
    brace = source.index('{', start)
    depth, end = 1, brace + 1
    while depth:
        if source[end] == '{': depth += 1
        elif source[end] == '}': depth -= 1
        end += 1
    functions.append(source[start:end])
(out / 'iris_driver_under_test.c').write_text('\n\n'.join(functions), encoding='utf-8')
start = source.index('static void bb_send_frame(')
brace = source.index('{', start)
depth, end = 1, brace + 1
while depth:
    if source[end] == '{': depth += 1
    elif source[end] == '}': depth -= 1
    end += 1
(out / 'ms_serial_under_test.c').write_text(source[start:end], encoding='utf-8')
for name in ['lens_app', 'lens_autofocus', 'debug_console', 'dac8830', 'rs485_motor', 'remote_can', 'vision_track', 'vision_uart', 'target_kf', 'gimbal_control', 'sensors']:
    src = (root / f'Core/Src/{name}.c').read_text(encoding='utf-8')
    src = src.replace('*(volatile uint32_t *)0x1FFF7A10U', '0x12345678U')
    src = src.replace('LENS_FLASH_ADDR', '((uintptr_t)lens_flash_memory)')
    src = re.sub(r'^#include "[^\n]+"\n', '', src, flags=re.M)
    (out / f'{name}_under_test.c').write_text(src, encoding='utf-8')
for name in ['lens_app', 'lens_autofocus', 'debug_console', 'dac8830', 'iris_driver', 'ms_serial', 'rs485_motor', 'remote_can', 'vision_track', 'vision_uart', 'gimbal_control', 'sensors']:
    exe = out / f'test_{name}.exe'
    subprocess.run([gcc, '-std=c99', '-Wall', '-Wextra', '-Werror',
                    '-I', str(root / 'tests/include'), '-I', str(root / 'Core/Inc'),
                    '-I', str(out), str(root / f'tests/test_{name}.c'), '-lm', '-o', str(exe)], check=True)
    subprocess.run([str(exe)], check=True)

# Exercise the actual SPD1200N2 byte parser with noise and corrupted frames.
src = (root / 'Core/Src/sensors.c').read_text(encoding='utf-8')
start = src.index('static void consume(')
brace = src.index('{', start)
depth, end = 1, brace + 1
while depth:
    if src[end] == '{': depth += 1
    elif src[end] == '}': depth -= 1
    end += 1
(out / 'range_parser_under_test.c').write_text(src[start:end], encoding='utf-8')
exe = out / 'test_range_parser.exe'
subprocess.run([gcc, '-std=c99', '-Wall', '-Wextra', '-Werror', '-I', str(out),
                str(root / 'tests/test_range_parser.c'), '-o', str(exe)], check=True)
subprocess.run([str(exe)], check=True)
