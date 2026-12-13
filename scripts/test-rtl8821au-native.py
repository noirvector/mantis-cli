#!/usr/bin/env python3
"""Build/run the RX lifetime regression under ASan/UBSan; no USB calls."""
from pathlib import Path
import platform
import shlex
import subprocess

root = Path(__file__).resolve().parents[1]
subprocess.run(['cargo','build','--release','--locked','--features','rtl8821au-lab-tx','--lib'], cwd=root, check=True)
archives = list((root/'target/release/build').glob('*/out/libmantis_8821au.a'))
archive = max(archives, key=lambda p:p.stat().st_mtime)
flags = shlex.split(subprocess.check_output(['pkg-config','--cflags','--libs','libusb-1.0'], text=True))
cmd = ['clang','-std=c11','-O1','-g','-fsanitize=address,undefined','-DWK8821_LAB_TX','-Ivendor/rtl8821au/src']
if platform.system() == 'Darwin':
    cmd += ['-mmacosx-version-min='+platform.mac_ver()[0]]
cmd += ['-I'+str(archive.parent),'tests/rtl8821au_rx_idle.c',str(archive),*flags,'-o','target/rtl8821au-rx-idle-test']
subprocess.run(cmd, cwd=root, check=True)
subprocess.run([str(root/'target/rtl8821au-rx-idle-test')], cwd=root, check=True)
