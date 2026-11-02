"""Host regression and Keil build only; never attaches to or flashes hardware."""
from pathlib import Path
import json
import subprocess
import sys

root = Path(__file__).resolve().parents[2]
out = Path(__file__).resolve().parent
commands = {
    'host': [r'C:\Windows\System32\WindowsPowerShell\v1.0\powershell.exe', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', str(root / 'tests/run_tests.ps1')],
    'build': [r'C:\Users\whw\.codex\skills\stm32-autodebug\.venv\Scripts\python.exe', r'C:\Users\whw\.codex\skills\stm32-autodebug\kit\run_autodebug.py', '--project', str(root / 'MDK-ARM/TB6612.uvprojx'), '--no-flash'],
}
results = {}
for name, command in commands.items():
    log_path = out / (name + '_final.log')
    with log_path.open('wb') as log:
        try:
            run = subprocess.run(command, cwd=root, stdout=log, stderr=subprocess.STDOUT, timeout=240)
            code = run.returncode
        except subprocess.TimeoutExpired:
            code = 124
    results[name] = {'exit_code': code, 'command': command, 'log': str(log_path)}
    print(name, 'exit:', code, flush=True)
    print(log_path.read_text(encoding='utf-8', errors='replace')[-1600:], flush=True)
    if name == 'build' and (root / 'MDK-ARM/build_autodebug.log').exists():
        (out / 'keil_final.log').write_bytes((root / 'MDK-ARM/build_autodebug.log').read_bytes())
(out / 'execution_results.json').write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding='utf-8')
sys.exit(0 if all(r['exit_code'] == 0 for r in results.values()) else 1)
