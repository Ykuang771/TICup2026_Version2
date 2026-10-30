import pathlib,zipfile,sys,json,hashlib
from pypdf import PdfReader
p=pathlib.Path(sys.argv[1]); out=pathlib.Path(sys.argv[2]); z=zipfile.ZipFile(p)
print('SHA256',hashlib.sha256(p.read_bytes()).hexdigest())
for n in z.namelist():
 if n.endswith(('.json','.epru')):
  b=z.read(n); f=out/('project2.json' if n.endswith('.json') else 'project.epru'); f.write_bytes(b); print(n,len(b),repr(b[:500]))
base=p.parent.parent
for pdf in [*list((base/'aaaaa题目').glob('*.pdf')),*list((base/'使用手册').glob('*.pdf'))]:
 r=PdfReader(pdf); text='\n'.join('PAGE '+str(i+1)+'\n'+(p.extract_text() or '') for i,p in enumerate(r.pages)); (out/(pdf.stem+'.txt')).write_text(text,encoding='utf-8'); print('PDF',pdf.name,len(r.pages))
