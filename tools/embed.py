from pathlib import Path
src = Path(__file__).resolve().parents[1] / 'src'
# Keep each raw string below MSVC's 16 KiB single-literal limit.
source = '\n' + src.joinpath('contact.h').read_text()
parts = ['R"SIMBOX(' + source[i:i+12000] + ')SIMBOX"' for i in range(0, len(source), 12000)]
src.joinpath('kernel.inc').write_text('static const char kernelText[]=' + '\n'.join(parts) + ';\n')
