"""Records the terminal app for the website, from the folder of the repository:

    pip install pyte
    python website/record/terminal.py fly website/public/data/terminal-fly.json
    python website/record/terminal.py training website/public/data/terminal-training.json

It runs the real app in a terminal of its own, sends keys, and keeps its screens as rows of
coloured text. `training` watches a training that has to run already, with `--watch`.
"""
import os,pty,sys,time,json,select,struct,fcntl,termios,pyte,signal
def record(cmd,cols,rows,script,fps=10,cwd=None):
    pid,fd=pty.fork()
    if pid==0:
        os.chdir(cwd); e=dict(os.environ,TERM='xterm-256color',COLORTERM='truecolor',TERMITE_IMAGE_PROTOCOL='cells')
        for k in ('NO_COLOR','TERM_PROGRAM','KITTY_WINDOW_ID'): e.pop(k,None)
        os.execvpe(cmd[0],cmd,e)
    fcntl.ioctl(fd,termios.TIOCSWINSZ,struct.pack('HHHH',rows,cols,0,0)); os.kill(pid,signal.SIGWINCH)
    scr=pyte.Screen(cols,rows); st=pyte.ByteStream(scr); t0=time.time(); frames=[]; script=list(script); end=script.pop()[0]; nxt=0
    log=b''
    while (t:=time.time()-t0)<end:
        r,_,_=select.select([fd],[],[],0.01)
        if r:
            try: d=os.read(fd,1<<16)
            except OSError: break
            log+=d
            if b'\x1b[6n' in d: os.write(fd,b'\x1b[1;1R')
            if b'\x1b[c' in d: os.write(fd,b'\x1b[?62;22c')
            try: st.feed(d)
            except Exception as x: pass
        while script and script[0][0]<=t: os.write(fd,script.pop(0)[1].encode())
        if t>=nxt:
            nxt=t+1/fps; out=[]
            for y in range(rows):
                runs=[]
                for x in range(cols):
                    c=scr.buffer[y][x]; s=(c.fg,c.bg,int(c.bold),int(c.reverse))
                    if runs and runs[-1][0]==s: runs[-1][1]+=c.data
                    else: runs.append([s,c.data])
                out.append(runs)
            frames.append((round(t,2),out))
    try: os.write(fd,b'q'); time.sleep(.5); os.kill(pid,signal.SIGTERM)
    except OSError: pass
    return frames,log

name,out=sys.argv[1:3]; cols,rows,cwd,B=116,36,'.','rustaerial'; fps=8 if name=='fly' else 2
if name=='fly':
    cmd=[B,'tui','examples/race.xml','--colours','dark','--set','actuator/*/control=2.943','--settle-rotors']
    keys=[(1,'F'),(1.6,' '),(3,'8'),(3.4,'8'),(4,'u'),(5.5,'7'),(6.2,'7'),(8,'8'),(9,'9'),(9.3,'9'),(9.6,'9'),(11,'d'),(12,'5'),(15,'')]; drop=.9
else:
    cmd=[B,'tui','--training','--colours','dark']; keys=[(1,'\r'),(62,'')]; drop=2
f,log=record(cmd,cols,rows,keys,fps,cwd)
styles=[];idx={};frames=[];prev=[None]*rows;t0=None
for t,rowsn in f:
    if t<drop: continue
    t0=t0 if t0 is not None else t; ch=[]
    for y,runs in enumerate(rowsn):
        r=[]
        for s,txt in runs:
            if s not in idx: idx[s]=len(styles); styles.append(s)
            r+= [idx[s],txt]
        if r!=prev[y]: ch.append([y,r]); prev[y]=r
    if ch: frames.append([round(t-t0,2),ch])
json.dump(dict(columns=cols,rows=rows,seconds=round(f[-1][0]-t0,2),styles=styles,frames=frames),open(out,'w'),separators=(',',':'),ensure_ascii=False)
print(name,len(frames),os.path.getsize(out)); print('\n'.join(''.join(r[1] for r in row) for row in f[-1][1]))
