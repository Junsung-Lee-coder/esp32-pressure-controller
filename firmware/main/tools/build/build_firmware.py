#!/usr/bin/env python3
"""Portable, source-preserving firmware build entry (run on a suitable build workstation).
Requires Python 3.8+, PlatformIO 6.1.19 and pinned packages from platformio.ini. No upload, serial, reset or publication.
Installed SDK archive stays unchanged: tools/build/overlay_extra.py checks pins and selects a project-private overlay.
--out must NOT exist. Build outputs/commands/exit, app.bin/ELF/map, .su and dependency versions are retained there.
Use local SSH configuration externally to transfer/invoke this same entry; no host/account/key is hardcoded here.
"""
import argparse,hashlib,json,os,shutil,subprocess,sys,time
from pathlib import Path

def H(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def validate_private_archive_loads(text, project, private):
    """Require the one exact private archive identity, permitting repeated GNU LOADs."""
    import posixpath,re
    def canon(value):
        value=value.strip().replace('\\','/')
        if not value.startswith('/') and not re.match(r'^[A-Za-z]:/',value):value=str(project).replace('\\','/')+'/'+value
        value=posixpath.normpath(value)
        return value.casefold() if re.match(r'^[A-Za-z]:/',value) else value
    loads=[line[5:].strip() for line in text.splitlines() if line.startswith('LOAD ') and line.rstrip().endswith('libesp_system.a')]
    selected={canon(s) for s in loads}
    if selected!={canon(str(private))}:raise RuntimeError('link did not select exact private overlay: '+str(loads))
    return sorted(selected)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--src',required=True,type=Path);p.add_argument('--env',default='cyd_st7789',choices=['cyd_st7789'])
    p.add_argument('--out',required=True,type=Path);p.add_argument('--pio',default='pio');p.add_argument('--jobs',type=int,default=2)
    p.add_argument('--libdeps',type=Path,help='optional existing PlatformIO libdeps root (readable and user-owned)')
    a=p.parse_args();src=a.src.resolve(strict=True);out=a.out.resolve()
    if out.exists() or out==src or src in out.parents or out in src.parents:raise SystemExit('out must be new and outside source')
    if not 1<=a.jobs<=8:raise SystemExit('jobs must be 1..8')
    # Capacity is checked here as well as by the build supervisor. Remote dependency expansion is NOT capped at source size.
    if shutil.disk_usage(out.parent).free<2_000_000_000:raise SystemExit('need >=2GB free build disk')
    for q in src.rglob('*'):
        if q.is_symlink():raise SystemExit('source symlink refused')
    out.mkdir(parents=True);w=out/'project'
    def ignored(parent,names):
        return [n for n in names if n in ('.git','.pio','__pycache__','build-ubsan') or (Path(parent)==src and n=='build')]
    shutil.copytree(src,w,ignore=ignored)
    # Only the disposable copy becomes writable; a frozen source tree stays sealed.
    for q in [w]+[x for x in w.rglob('*') if x.is_dir()]:os.chmod(q,q.stat().st_mode|0o700)
    manifest={str(q.relative_to(w)).replace('\\','/'):H(q) for q in sorted(w.rglob('*')) if q.is_file()}
    digest=hashlib.sha256(''.join(k+' '+v+'\n' for k,v in sorted(manifest.items())).encode()).hexdigest()
    env=os.environ.copy()
    if a.libdeps:env['PLATFORMIO_LIBDEPS_DIR']=str(a.libdeps.resolve(strict=True))
    cmd=[a.pio,'run','-d',str(w),'-e',a.env,'-j',str(a.jobs),'-v']
    build_members={k:v for k,v in manifest.items() if k.startswith(('src/','lib/','sdk_overlay/','.tls-closure/')) or k in ('platformio.ini','assets/font_ko_data.h','tools/build/build_firmware.py','tools/build/overlay_extra.py','tools/build/tls_extra.py')}
    build_digest=hashlib.sha256(''.join(k+' '+v+'\n' for k,v in sorted(build_members.items())).encode()).hexdigest()
    st=time.time();r={'schema':'portable-firmware-build/1','argv':cmd,'source_tree_sha256':digest,'source_members':manifest,'build_input_sha256':build_digest,'build_input_members':build_members,'at':st,'env':a.env,'python':sys.version,'platform':sys.platform}
    try:
        with open(out/'pio.log','wb')as log:code=subprocess.run(cmd,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
        r.update(exit=code,seconds=time.time()-st)
        b=w/'.pio/build'/a.env
        if code==0:
            for name in ['firmware.bin','firmware.elf','firmware.map','partitions.bin']:
                q=b/name
                if not q.is_file():raise RuntimeError('missing artifact '+name)
                shutil.copyfile(q,out/name)
            su=out/'su';su.mkdir()
            for q in b.rglob('*.su'):
                dest=su/q.relative_to(b);dest.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(q,dest)
            shutil.copytree(b/'sdk-overlay',out/'sdk-overlay')
            mt=(out/'firmware.map').read_text(errors='replace')
            # Verify actual link selected ONLY the private archive, not the installed SDK's same-named one.
            loads=validate_private_archive_loads(mt,w,b/'sdk-overlay/libesp_system.a')
            if (out/'firmware.bin').stat().st_size>0x1e0000:raise RuntimeError('APP exceeds OTA slot')
            r['libesp_system_loads']=loads;r['artifacts']={n:{'bytes':(out/n).stat().st_size,'sha256':H(out/n)} for n in ['firmware.bin','firmware.elf','firmware.map','partitions.bin']}
            r['su_files']=len(list(su.rglob('*.su')))
        with open(out/'versions.log','wb')as log:subprocess.run([a.pio,'pkg','list','-d',str(w),'-e',a.env],env=env,stdout=log,stderr=subprocess.STDOUT)
    except Exception as e:r.update(exit=3,error=repr(e));code=3
    (out/'BUILD.json').write_text(json.dumps(r,indent=1));print(json.dumps({k:v for k,v in r.items() if k!='source_members'},indent=1));return code
if __name__=='__main__':raise SystemExit(main())
