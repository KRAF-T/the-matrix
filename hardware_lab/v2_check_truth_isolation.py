#!/usr/bin/env python3
"""Short headless check: evaluation pose is supervisor-only and opt-in."""
import json
from pathlib import Path
import socket
import subprocess
import time

ROOT=Path(__file__).resolve().parents[1]

def free_block(offset):
    for _ in range(100):
        a=socket.socket();b=socket.socket()
        try:
            a.bind(('127.0.0.1',0));p=a.getsockname()[1]
            if p+offset>65535:continue
            if offset:
                b.bind(('127.0.0.1',p+offset))
            return p
        except OSError:continue
        finally:a.close();b.close()
    raise RuntimeError('no free ports')


def request(port,action,nonce=None):
    with socket.create_connection(('127.0.0.1',port),timeout=2) as sock:
        sock.settimeout(2)
        with sock.makefile('rb') as stream:
            body={'action':action}
            if nonce is not None:body['nonce']=nonce
            sock.sendall(json.dumps(body).encode()+b'\n')
            return json.loads(stream.readline())


def trial(enabled, carton_trace=False):
    command=free_block(1);camera=free_block(3);supervisor=free_block(0)
    while len({command,command+1,camera,camera+3,supervisor})<5:
        command=free_block(1);camera=free_block(3);supervisor=free_block(0)
    nonce='v2-eval-guard-test'
    flags=['godot','--headless','--path',str(ROOT),'--log-file','/tmp/v2-truth-guard.log','--',
           '--sensor-foundations','--dual-robot','--clean',f'--command-port={command}',f'--stream-port={camera}',
           f'--supervisor-port={supervisor}',f'--supervisor-nonce={nonce}']
    if enabled:flags.append('--evaluation')
    if carton_trace:flags.append('--evaluation-carton-trace')
    proc=subprocess.Popen(flags,cwd=ROOT,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    try:
        deadline=time.monotonic()+15
        while True:
            try:
                status=request(supervisor,'status',nonce);break
            except OSError:
                if proc.poll() is not None or time.monotonic()>deadline:raise RuntimeError('simulator did not start')
                time.sleep(.05)
        assert status.get('ok')
        assert request(supervisor,'evaluation_pose','incorrect').get('ok') is False
        result=request(supervisor,'evaluation_pose',nonce)
        assert result.get('ok') is enabled, result
        if enabled:
            assert len(result['yellow_godot'])==3 and len(result['blue_godot'])==3
            assert ('stones' in result) is carton_trace
            if carton_trace:assert len(result['stones'])==30
        response=request(command,'evaluation_pose')
        assert response.get('ok') is False and 'yellow_godot' not in response and 'blue_godot' not in response,response
    finally:
        proc.terminate()
        try:proc.wait(timeout=5)
        except subprocess.TimeoutExpired:proc.kill();proc.wait()

if __name__=='__main__':
    trial(False);trial(True);trial(True, True)
    print('PASS: supervisor nonce, evaluation/carton opt-in and robot-port isolation')
