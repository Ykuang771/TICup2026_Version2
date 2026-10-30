import zipfile,sys,pathlib,importlib.util
p=pathlib.Path(sys.argv[1]);o=pathlib.Path(sys.argv[2]);z=zipfile.ZipFile(p)
(o/'pcb_preview.webp').write_bytes(z.read('IMAGE/71dac4c8dccad613.webp'))
print({n:bool(importlib.util.find_spec(n)) for n in ['fitz','shapely','scipy','matplotlib','ngspice']})
if importlib.util.find_spec('fitz'):
 import fitz
 d=fitz.open(str(p.parent.parent/'aaaaa题目'/'H题_车载平衡滚球运动控制系统.pdf'))
 for i in range(len(d)): d[i].get_pixmap(matrix=fitz.Matrix(1.3,1.3)).save(str(o/('question_'+str(i+1)+'.png')))
