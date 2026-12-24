"""Local dependency installer and Python launcher. Does not change site-packages."""
from pathlib import Path
import hashlib
import os
import platform
import struct
import subprocess
import sys
import zipfile
import shutil
import urllib.request
import time

ROOT = Path(__file__).resolve().parent
DEPS = ROOT / ".deps"
ASSET_URL = "https://github.com/metadriverse/metadrive/releases/download/MetaDrive-0.4.3/assets.zip"
SHA = "4f0da9f5143a1258131c5b55f77bdf170c0f9bce8a9f18dd41b3678df779eac9"

def run():
    if sys.version_info[:2] not in ((3,10),(3,11)) or struct.calcsize("P")!=8:
        sys.exit("Use 64-bit Python 3.11 (recommended) or 3.10. MetaDrive 0.4.3 requires Python below 3.12.")
    key=hashlib.sha256((ROOT/"requirements.txt").read_bytes()+sys.implementation.cache_tag.encode()
                       +platform.system().encode()+platform.machine().encode()).hexdigest()
    flag=DEPS/"beamstudy-ready.txt"
    if sys.argv[1:]==["setup"]:
        if not flag.is_file() or flag.read_text().strip()!=key:
            if DEPS.exists():
                sys.exit("An incompatible or incomplete .deps folder exists. Rename it and run setup again.")
            temp=ROOT/(".install-"+str(os.getpid()))
            print("Installing local packages via pip. Allow about 2 GB of free disk space.",flush=True)
            subprocess.run([sys.executable,"-m","pip","install","--disable-pip-version-check",
                 "--no-warn-script-location","--target",str(temp),"--ignore-installed",
                 "--timeout","100","--retries","4","-r",str(ROOT/"requirements.txt")],check=True)
            temp.rename(DEPS)
            flag.write_text(key)
        assets=DEPS/"metadrive"/"assets"
        if not (assets/"version.txt").is_file():
            cached=ROOT/"assets.zip"
            if not cached.exists():
                print("Fetching the official MetaDrive 0.4.3 assets (about 128 MiB)...",flush=True)
                part=ROOT/".assets-download"
                for attempt in range(3):
                    try:
                        with urllib.request.urlopen(ASSET_URL,timeout=120) as r,part.open("wb") as f:
                            shutil.copyfileobj(r,f)
                        part.replace(cached)
                        break
                    except OSError:
                        if attempt==2:
                            print("Save the official archive next to local.py as assets.zip and retry setup.")
                            raise
                        time.sleep(2)
            with cached.open("rb") as f:
                h=hashlib.sha256()
                for buf in iter(lambda:f.read(1024*1024),b""):
                    h.update(buf)
            if h.hexdigest()!=SHA:
                sys.exit(f"Unexpected SHA256 for assets.zip. Check the official release before extracting. Expected {SHA}")
            stage=DEPS/"asset-stage"
            with zipfile.ZipFile(cached) as ar:
                ar.extractall(stage)
            if (stage/"assets"/"version.txt").read_text().strip()!="0.4.3":
                sys.exit("Asset version mismatch")
            (stage/"assets").rename(assets)
        if (assets/"version.txt").read_text().strip()!="0.4.3":
            sys.exit("Existing assets are incompatible. Rename .deps and repeat setup.")
        print("Local dependencies and assets are ready.", flush=True)
        args=["doctor"]
    else:
        if not flag.is_file() or flag.read_text().strip()!=key:
            sys.exit("Run setup first using the same Python interpreter.")
        args=sys.argv[1:]
    env=os.environ.copy()
    env.update(PYTHONPATH=str(DEPS),PYTHONNOUSERSITE="1",PYTHONHASHSEED="0",
               MPLBACKEND="Agg",PYGAME_HIDE_SUPPORT_PROMPT="1")
    return subprocess.call([sys.executable,"-S","-u",str(ROOT/"beamstudy.py")]+args, env=env,cwd=ROOT)

if __name__=="__main__":
    raise SystemExit(run())
