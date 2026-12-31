from pathlib import Path
src=Path(__file__).resolve().parents[1]/'src'
src.joinpath('kernel.inc').write_text('static const char kernelText[]=R"SIMBOX(\n'+src.joinpath("contact.h").read_text()+')SIMBOX";\n')
