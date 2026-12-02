"""PlatformIO post-framework hook. Assemble the checked project SDK overlay into a PRIVATE archive.
Never modifies the installed SDK. It is intentionally an error to use an unqualified SDK archive/config.
"""
from pathlib import Path
import hashlib,json,subprocess,shutil,struct
Import('env')
R=Path(env.subst('$PROJECT_DIR'))
D=Path(env.subst('$BUILD_DIR'))/'sdk-overlay'
D.mkdir(parents=True,exist_ok=True)
F=Path(env.PioPlatform().get_package_dir('framework-arduinoespressif32'))
SDK=F/'tools/sdk/esp32'
P=json.loads((R/'sdk_overlay/PROVENANCE.json').read_text())
A=json.loads((R/'sdk_overlay/assembly.json').read_text())
E=R/'sdk_overlay/esp_system/port/soc/esp32'
def H(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def members(b):
    assert b[:8]==b'!<arch>\n';at=8;out=[];names=b''
    while at<len(b):
        h=b[at:at+60];assert len(h)==60 and h[-2:]==b'`\n';n=int(h[48:58]);v=b[at+60:at+60+n]
        assert len(v)==n;name=h[:16].rstrip(b' ')
        if name==b'//':names=v
        elif name.startswith(b'/') and name[1:].isdigit():
            off=int(name[1:]);name=names[off:names.index(b'/\n',off)]
        elif name!=b'/':name=name.rstrip(b'/')
        out.append((name,v));at+=60+n+(n&1)
    assert at==len(b);return out
orig=SDK/'lib/libesp_system.a'
assert H(orig)==P['original_binary']['archive_sha256'],'unqualified SDK archive'
assert H(SDK/'qio_qspi/include/sdkconfig.h')==P['assembly']['sdkconfig_sha256'],'unqualified SDK config'
assert H(E/'highint_hdl.S.vendor-v4.4.7')==P['vendor_source']['sha256'],'vendor source mismatch'
om=members(orig.read_bytes());member=P['original_binary']['member'].encode()
assert len([v for n,v in om if n==member])==1
assert hashlib.sha256(next(v for n,v in om if n==member)).hexdigest()==P['original_binary']['member_sha256']
tc=Path(env.PioPlatform().get_package_dir('toolchain-xtensa-esp32'))/'bin'
suffix='.exe' if (tc/'xtensa-esp32-elf-g++.exe').exists() else ''
cxx=tc/('xtensa-esp32-elf-g++'+suffix);ar=tc/('xtensa-esp32-elf-gcc-ar'+suffix)
# Qualified historical recipe uses qio_qspi sdkconfig even for a DIO image. Do not replace it with env.CPPPATH blindly.
incs=['-I'+str(SDK/x.replace('@CONFIG@',A['sdkconfig'])) for x in A['includes']]
shutil.copyfile(E/'highint_hdl.S',D/'highint_hdl.S')
cmd=[str(cxx),'-c','-x','assembler-with-cpp',*A['flags'],*incs,'-MMD','-MF','highint_hdl.S.d','highint_hdl.S','-o','highint_hdl.S.obj']
with open(D/'assemble.log','wb')as log:subprocess.run(cmd,cwd=D,stdout=log,stderr=subprocess.STDOUT,check=True)
private=D/'libesp_system.a';shutil.copyfile(orig,private)
acmd=[str(ar),'rD',str(private.resolve()),'highint_hdl.S.obj']
with open(D/'archive.log','wb')as log:subprocess.run(acmd,cwd=D,stdout=log,stderr=subprocess.STDOUT,check=True)
nm=members(private.read_bytes());assert [n for n,v in nm]==[n for n,v in om]
for (n,o),(_,v) in zip(om,nm):
    if n==b'/':continue # GNU symbol table offsets change legitimately
    assert v==((D/'highint_hdl.S.obj').read_bytes() if n==member else o),'other SDK member modified'
receipt={'schema':'overlay-build/1','archive_sha256':H(orig),'private_archive_sha256':H(private),'member_sha256':H(D/'highint_hdl.S.obj'),'source_sha256':H(D/'highint_hdl.S'),'sdkconfig_sha256':H(SDK/'qio_qspi/include/sdkconfig.h'),'commands':[cmd,acmd],'other_members_equal':True,'framework':str(F),'toolchain':str(tc)}
(D/'OVERLAY.json').write_text(json.dumps(receipt,indent=1))
env.Prepend(LIBPATH=[str(D.resolve())])
env.Append(CCFLAGS=['-fstack-usage'])

# Same supported RX16K/TX4K and ECP2 archive route, normal secure-client layout.
import runpy
runpy.run_path(str(R/"tools/build/tls_extra.py"),init_globals={"env":env})
