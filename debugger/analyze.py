import os
import glob
import csv

data_dir = '../sensordata'
files = glob.glob(os.path.join(data_dir, '*.csv'))

def test_final_algo(rows):
    if not rows: return []
    baseline = rows[0]['light']
    detections = []
    cooldown = 0
    
    for row in rows:
        light = row['light']
        ts = row['ts']
        
        if cooldown > 0:
            cooldown -= 1
            continue
            
        dyn_threshold = 5 + (baseline // 64)
            
        if abs(light - baseline) >= dyn_threshold:
            # wait, simulate verifyLight
            # Since verifyLight reads immediately, we just check the current light again
            detections.append(ts)
            cooldown = 4 # simulate deep sleep cooldown + audio playing time
            # in real code, baseline is reset to current light after cooldown
            # Let's reset baseline
            baseline = light
        else:
            baseline = (baseline * 63 + light) / 64
            
    return detections

for f in files:
    filename = os.path.basename(f)
    try:
        rows = []
        presses = []
        with open(f, 'r') as csvfile:
            reader = csv.reader(csvfile)
            headers = next(reader, None)
            for row in reader:
                if len(row) < 6: continue
                ts = int(row[0])
                light = int(row[1])
                btn = int(row[5])
                rows.append({'ts': ts, 'light': light, 'btn': btn})
                if btn == 1023:
                    presses.append(ts)
        
        unique_presses = []
        for p in presses:
            if not unique_presses or p - unique_presses[-1] > 2000:
                unique_presses.append(p)
                
        detections = test_final_algo(rows)
        
        print(f"=== {filename} ===")
        print(f"  Presses:    {unique_presses}")
        print(f"  Detections: {detections}")
        
    except Exception as e:
        print(f"Error: {e}")
