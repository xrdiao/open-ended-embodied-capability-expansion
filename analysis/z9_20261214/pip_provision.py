import json,subprocess as s,io,zipfile,hashlib
def fetch(u):
 return s.check_output(['curl','-4','-fsSL','--max-time','25','--retry','2',u])
x=json.loads(fetch('https://pypi.org/pypi/pip/25.1.1/json'))
w=next(a for a in x['urls'] if a['filename'].endswith('whl'));b=fetch(w['url']);assert hashlib.sha256(b).hexdigest()==w['digests']['sha256'];zipfile.ZipFile(io.BytesIO(b)).extractall('site');print(w['url'],w['digests']['sha256'])
