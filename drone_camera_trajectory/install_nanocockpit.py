"""Download only the official NanoCockpit receiver into local vendor/.

Preserves the upstream license. No firmware changes or flight commands.
"""
import io
from pathlib import Path
import urllib.request
import zipfile

ROOT = Path(__file__).resolve().parent / "vendor" / "nanocockpit"
URL = "https://codeload.github.com/idsia-robotics/nanocockpit/zip/refs/heads/main"
PREFIX = "nanocockpit-main/src/client/aideck_cpx_streamer/aideck_cpx_streamer/"


def main():
    print("Descargando receptor oficial de idsia-robotics/nanocockpit...", flush=True)
    with urllib.request.urlopen(URL, timeout=30) as response:
        archive = zipfile.ZipFile(io.BytesIO(response.read()))
    files = {}
    for name in archive.namelist():
        if name.startswith(PREFIX) and name.endswith('.py'):
            relative = Path("aideck_cpx_streamer") / name[len(PREFIX):]
            if ".." in relative.parts or relative.is_absolute():
                raise ValueError("Ruta inesperada en archivo remoto")
            files[relative] = archive.read(name)
    if Path("aideck_cpx_streamer/cpx/streamer.py") not in files:
        raise RuntimeError("La estructura oficial cambio; no se instalo el receptor")
    files[Path("LICENSE")] = archive.read("nanocockpit-main/LICENSE")
    files[Path("SOURCE.txt")] = (URL + "\nUpstream main snapshot; unmodified Python sources.\n").encode()
    for relative, data in files.items():
        target = ROOT / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
    print(f"Instalado: {ROOT}")


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError) as exc:
        raise SystemExit(f"No se pudo instalar el receptor: {exc}")
