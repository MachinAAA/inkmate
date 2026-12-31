import os
import subprocess
import sys
import time

ROOT = r'D:/prowork/2026-12-29-20-39-26'
JAVA = os.path.join(ROOT, '.tools/jre21/jdk-21.0.13.1+2-jre/bin/java.exe')
JAR = os.path.join(ROOT, '.tools/freerouting/fr-2.1.0.jar')
RUN_DIR = os.path.join(ROOT, '.tools/freerouting/run')
os.makedirs(RUN_DIR, exist_ok=True)


def route(board_name, passes=60, timeout_s=300):
    dsn = os.path.join(RUN_DIR, f'{board_name}.dsn')
    ses = os.path.join(RUN_DIR, f'{board_name}.ses')
    if os.path.exists(ses):
        os.remove(ses)
    cmd = [JAVA, '-Duser.language=en', '-Duser.country=US', '-jar', JAR,
           '-de', dsn, '-do', ses, '-mp', str(passes), '-mt', '1']
    log_p = os.path.join(RUN_DIR, f'{board_name}_fr.log')
    t0 = time.time()
    with open(log_p, 'w', encoding='utf-8') as lf:
        p = subprocess.Popen(cmd, cwd=RUN_DIR, stdout=lf, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        while True:
            rc = p.poll()
            if rc is not None:
                break
            if time.time() - t0 > timeout_s:
                print(f'[{board_name}] timeout {timeout_s}s reached, terminating Java...')
                p.kill()
                break
            time.sleep(2.0)
    rc_code = p.returncode; print(f'[{board_name}] Freerouting finished java_rc={rc_code} exists ses={os.path.exists(ses)} time={time.time()-t0:.1f}s', flush=True)
    lines = open(log_p, encoding='utf-8', errors='replace').read().splitlines()
    for ln in lines:
        if 'pass #' in ln or 'completed' in ln or 'Saving' in ln or 'ERROR' in ln or 'Exception' in ln:
            print(' ', ln)


if __name__ == '__main__':
    name = sys.argv[1]
    passes = int(sys.argv[2]) if len(sys.argv) > 2 else 60
    ts = int(sys.argv[3]) if len(sys.argv) > 3 else 300
    try:
        route(name, passes, ts)
    except Exception as e:
        print('wrapper error:', e)
    sys.exit(0)
