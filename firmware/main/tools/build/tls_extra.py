# Task-private supported TLS/crypto archive selection, after prebuild validation.
from pathlib import Path
import json,hashlib,shutil
if 'env' not in globals():
 Import('env')
R=Path(env.subst('$PROJECT_DIR'));D=Path(env.subst('$BUILD_DIR'))/'sdk-overlay';D.mkdir(parents=True,exist_ok=True);C=R/'sdk_overlay/tls';B=R/'.tls-closure'
def H(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
q=json.loads((B/'TLS-CLOSURE.json').read_text(encoding='utf-8'));c=json.loads((C/'ACCEPTED-CRYPTO.json').read_text(encoding='utf-8'));assert q['native_context_layout_equal']and q['native_layout_after'][:2]==[16717,4429]and q['crypto_recompiled']is False
assert H(B/'libmbedtls_2.a')==q['private_archive_SHA256']and H(C/'libmbedcrypto.a')==c['private_archive_SHA256'];assert H(C/'config_override.h')==q['override_SHA256']
for src,name in [(B/'libmbedtls_2.a','libmbedtls_2.a'),(C/'libmbedcrypto.a','libmbedcrypto.a'),(B/'TLS-CLOSURE.json','TLS-CLOSURE.json'),(C/'ACCEPTED-CRYPTO.json','CRYPTO-OVERLAY.json')]:shutil.copyfile(src,D/name)
env.Prepend(LIBPATH=[str(D)])
# Environment-wide forced header reaches all app/framework/private secure TUs.
# The TLS archive was compiled with this exact header; stock TLS cannot be used.
print('SELECTED_PRIVATE_TLS '+q['private_archive_SHA256']+' CRYPTO_REUSED '+c['private_archive_SHA256'])
