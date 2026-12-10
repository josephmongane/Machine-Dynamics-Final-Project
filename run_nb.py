"""Minimal headless notebook executor (nbconvert is not installed): runs every code cell in
order with jupyter_client + ipykernel and writes the outputs back in place."""
import json, sys, time
from queue import Empty
from jupyter_client.manager import start_new_kernel

path = sys.argv[1]
cell_timeout = float(sys.argv[2]) if len(sys.argv) > 2 else 900
nb = json.load(open(path))
import os
km, kc = start_new_kernel(kernel_name='python3', cwd=os.path.dirname(os.path.abspath(path)))
kc.execute("%matplotlib inline", store_history=False)
kc.get_shell_msg(timeout=60)
count = 0
failed = False
for cell in nb['cells']:
    if cell['cell_type'] != 'code':
        continue
    src = ''.join(cell['source'])
    msg_id = kc.execute(src)
    outputs = []
    t0 = time.time()
    while True:
        try:
            msg = kc.get_iopub_msg(timeout=max(1, cell_timeout - (time.time() - t0)))
        except Empty:
            print('cell timed out'); failed = True; break
        if msg['parent_header'].get('msg_id') != msg_id:
            continue
        mt, c = msg['msg_type'], msg['content']
        if mt == 'status' and c['execution_state'] == 'idle':
            break
        if mt == 'execute_input':
            count = c['execution_count']
        elif mt == 'stream':
            if outputs and outputs[-1]['output_type'] == 'stream' and outputs[-1]['name'] == c['name']:
                outputs[-1]['text'] += c['text']
            else:
                outputs.append({'output_type': 'stream', 'name': c['name'], 'text': c['text']})
        elif mt in ('display_data', 'execute_result'):
            o = {'output_type': mt, 'data': c['data'], 'metadata': c.get('metadata', {})}
            if mt == 'execute_result':
                o['execution_count'] = c['execution_count']
            outputs.append(o)
        elif mt == 'error':
            outputs.append({'output_type': 'error', 'ename': c['ename'], 'evalue': c['evalue'], 'traceback': c['traceback']})
            failed = True
    for o in outputs:
        if o['output_type'] == 'stream':
            o['text'] = o['text'].splitlines(True)
    cell['outputs'] = outputs
    cell['execution_count'] = count
    print(f"cell {count}: {time.time()-t0:.1f} s, {'ERROR' if any(o['output_type']=='error' for o in outputs) else 'ok'}", flush=True)
    if failed:
        break
kc.stop_channels(); km.shutdown_kernel(now=True)
json.dump(nb, open(path, 'w'), indent=1, ensure_ascii=False)
open(path, 'a').write('\n')
print('FAILED' if failed else 'ALL CELLS OK')
