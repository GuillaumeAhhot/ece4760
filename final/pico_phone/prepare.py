"""Run from this kit with the path to a clean COPY of your Pico project."""
import sys
import shutil
from pathlib import Path

root = Path(sys.argv[1]).resolve()
aec = root / 'aec.c'
phone = root / 'pico_phone.c'
source = aec.read_text(encoding='utf-8')
changes = [
    ('static float suppress_gain;', '''static float suppress_gain;
uint32_t bench_train, bench_hold, bench_trip;
float bench_gain;'''),
    ('hold_frames = 15;', 'hold_frames = 15;\n            bench_trip = 1;'),
    ('if (hold_frames) hold_frames--;', '''bench_train = train;
        bench_hold = hold_frames != 0;
        if (hold_frames) hold_frames--;'''),
    ('suppress_gain = suppress_target;', 'suppress_gain = suppress_target;\n        bench_gain = suppress_target;')]
for old, new in changes:
    if source.count(old) != 1 or 'bench_gain' in aec.read_text(encoding='utf-8'):
        sys.exit('Expected the original supplied aec.c in a fresh project copy.')
    source = source.replace(old, new)
if not phone.exists() or not (root/'CMakeLists.txt').exists():
    sys.exit('Supply the project folder containing pico_phone.c and CMakeLists.txt.')
for path in (phone, aec):
    if path.with_suffix('.c.original').exists():
        sys.exit('Backup exists. Use a clean project copy.')
for path in (phone, aec):
    shutil.copy2(path, path.with_suffix('.c.original'))
try:
    aec.write_text(source, encoding='utf-8')
    shutil.copyfile(Path(__file__).with_name('pico_phone.c'), phone)
except Exception:
    for path in (phone, aec):
        shutil.copy2(path.with_suffix('.c.original'), path)
    raise
print('Benchmark sources installed. Build in a fresh build directory.')
