import os, signal, subprocess, sys, time

ROOT = r'D:/prowork/2026-12-29-20-39-26'
JAVA = os.path.join(ROOT, '.tools/jre21/jdk-21.0.13.1+2-jre/bin/java.exe')
JAR = os.path.join(ROOT, '.tools/freerouting/fr-2.1.0.jar')
RUN_DIR = os.path.join(ROOT, '.tools/freerouting/run')
dsn = os.path.join(RUN_DIR, 'mainboard.dsn')
ses = os.path.join(RUN_DIR, 'mainboard.ses')
log_p = os.path.join(RUN_DIR, 'dump_fr.log')

cmd = [JAVA, '-Duser.language=en', '-Duser.country=US', '-jar', JAR, '-de', dsn, '-do', ses, '-mp', '2', '-mt', '1']
with open(log_p, 'w', encoding='utf-8') as lf:
    p = subprocess.Popen(cmd, cwd=RUN_DIR, stdout=lf, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                         creationflags=subprocess.CREATE_NEW_PROCESS_GROUP)
    t0 = time.time()
    dumped = False
    while time.time() - t0 < 150:
        txt = open(log_p, encoding='utf-8', errors='replace').read() if os.path.exists(log_p) else ''
        if 'Optimization was completed' in txt and not dumped:
            time.sleep(4.0)
            p.send_signal(signal.CTRL_BREAK_EVENT)
            time.sleep(3.0)
            dumped = True
            break
        if p.poll() is not None:
            print('Java exited early rc=', p.returncode)
            break
        time.sleep(1.0)
    if p.poll() is None:
        p.kill()
print('DONE exists ses:', os.path.exists(ses))
txt = open(log_p, encoding='utf-8', errors='replace').read()
idx = txt.find('Full thread dump')
if idx >= 0:
    open(os.path.join(ROOT, 'scripts/fr_threaddump.txt'), 'w', encoding='utf-8').write(txt[idx:])
    print('saved thread dump, chars:', len(txt) - idx)
else:
    print(txt[-1500:])
sys.exit(0)
