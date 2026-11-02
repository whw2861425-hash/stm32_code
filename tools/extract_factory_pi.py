"""Extract the user's WHEELTEC PI bodies for independent host comparison.

Usage: python tools/extract_factory_pi.py <factory balance.c>
The math bodies are preserved; names and an observation hook are test-only.
"""
import hashlib
from pathlib import Path
import sys

source_path = Path(sys.argv[1])
source_bytes = source_path.read_bytes()
source = source_bytes.decode("gb18030")
parts = [
    "/* WHEELTEC supplied reference, extracted for local regression tests.\n"
    "   Original attribution: WHEELTEC / Wheel Fun Technology (Dongguan).\n"
    f"   Source SHA256: {hashlib.sha256(source_bytes).hexdigest()}\n"
    "   Original: BALANCE/balance.c, Incremental_PI_A/B/C/D.\n"
    "   Changes: test names and float-output observation only. */\n",
    '#include "factory_pi_reference.h"\n',
    "typedef unsigned char u8;\n"
    "enum { Omni_Car=1, Akm_Car=2, Diff_Car=3, FourWheel_Car=4, Tank_Car=5 };\n"
    "static float Velocity_KP, Velocity_KI;\n"
    "static u8 start_clear, clear_state, clear_done_once;\n"
    "static u8 Car_Mode = FourWheel_Car;\n"
    "float factory_observed_output[4];\n",
]
for index, letter in enumerate("ABCD"):
    name = f"Incremental_PI_{letter}"
    start = source.index(f"int {name}")
    body = source.index("{", start)
    level, end = 1, body + 1
    while level:
        level += (source[end] == "{") - (source[end] == "}")
        end += 1
    function = source[start:end].replace(name, f"Factory_PI_{letter}", 1)
    function = function.replace("return Pwm;", f"factory_observed_output[{index}] = Pwm;\n\t return Pwm;", 1)
    parts.append(function + "\n")
parts.append(
    "int FactoryPI_Update(unsigned channel, float encoder, float target, float kp, float ki_discrete)\n"
    "{\n  Velocity_KP=kp; Velocity_KI=ki_discrete;\n  switch(channel) {\n"
    "    case 0: return Factory_PI_A(encoder,target);\n"
    "    case 1: return Factory_PI_B(encoder,target);\n"
    "    case 2: return Factory_PI_C(encoder,target);\n"
    "    case 3: return Factory_PI_D(encoder,target);\n"
    "    default: return 0;\n  }\n}\n"
)
destination = Path(__file__).resolve().parent.parent / "tests" / "fixtures" / "factory_pi_reference.c"
destination.parent.mkdir(parents=True, exist_ok=True)
destination.write_text("\n".join(parts), encoding="utf-8")
print(f"Extracted four PI bodies; source SHA256 {hashlib.sha256(source_bytes).hexdigest()}")
