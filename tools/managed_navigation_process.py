#!/usr/bin/env python3
"""Own a navigation process group without matching or killing unrelated names."""
import argparse,json,os,signal,subprocess,sys,time
from pathlib import Path


def identity(pid):
    try:
        text=Path(f'/proc/{pid}/stat').read_text();fields=text[text.rfind(')')+2:].split()
        return {'pid':pid,'parent':int(fields[1]),'group':int(fields[2]),'start':fields[19],'state':fields[0]}
    except (FileNotFoundError,ProcessLookupError,PermissionError,ValueError):return None


def current(record):
    value=identity(record['pid'])
    return value is not None and value['start']==record['start'] and value['state']!='Z'


def owned(folder):
    rows=[]
    for path in Path(folder).glob('*.json'):
        try:
            record=json.loads(path.read_text())
            if current(record):rows.append(record)
        except (OSError,ValueError,KeyError):continue
    return rows


def stop(folder):
    roots=owned(folder);all_processes={}
    for path in Path('/proc').iterdir():
        if path.name.isdigit():
            row=identity(int(path.name))
            if row:all_processes[row['pid']]=row
    selected={r['pid']:r for r in roots}
    while True:
        added={pid:r for pid,r in all_processes.items() if r['parent'] in selected and pid not in selected}
        if not added:break
        selected.update(added)
    for record in roots:
        if current(record) and os.getpgid(record['pid'])==record['pid']:
            try:os.killpg(record['pid'],signal.SIGTERM)
            except ProcessLookupError:pass
    deadline=time.monotonic()+3.
    while any(current(r) for r in selected.values()) and time.monotonic()<deadline:time.sleep(.05)
    for record in selected.values():
        if current(record):
            try:os.kill(record['pid'],signal.SIGKILL)
            except ProcessLookupError:pass
    for path in Path(folder).glob('*.json'):
        try:
            if not current(json.loads(path.read_text())):path.unlink()
        except (OSError,ValueError,KeyError):continue


def main():
    ap=argparse.ArgumentParser();ap.add_argument('action',choices=['start','stop','running']);ap.add_argument('registry');ap.add_argument('command',nargs=argparse.REMAINDER)
    a=ap.parse_args();folder=Path(a.registry);folder.mkdir(parents=True,exist_ok=True)
    if a.action=='running':return 0 if owned(folder) else 1
    if a.action=='stop':stop(folder);return 0
    command=a.command[1:] if a.command[:1]==['--'] else a.command
    if not command:raise ValueError('No command')
    process=subprocess.Popen(command,start_new_session=True)
    record=identity(process.pid)
    if record is not None:
        record['command']=command
        (folder/f'{process.pid}.json').write_text(json.dumps(record))
    return process.wait()
if __name__=='__main__':raise SystemExit(main())
