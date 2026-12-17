"""Run from the directory containing results/."""
import json
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np

distance = []
for report in Path('results').glob('*/summary.json'):
    folder = report.parent
    r = json.loads(report.read_text())
    config = json.loads((folder/'config.json').read_text())
    if not config.get('complete') or not r['frames_logged']:
        continue
    if config['test']=='distance' and config['distance'] is not None and r['rssi_dbm'] and r['gap_pct'] is not None:
        distance.append((config['distance'],r['rssi_dbm']['mean'],r['gap_pct']))
    frames = np.genfromtxt(folder/'frames.csv',delimiter=',',names=True,ndmin=1)
    fig,axes = plt.subplots(3,1,figsize=(10,7),sharex=True,layout='constrained')
    t=frames['audio_s']
    axes[0].plot(t,frames['aec_us']/1000,lw=.7)
    axes[0].axhline(8,color='r',ls='--')
    axes[0].set_ylabel('Core 1 time (ms)')
    axes[1].plot(t,frames['ring'],lw=.8,color='teal')
    axes[1].set_ylabel('Queued frames')
    for name in ('far','near','out'):
        axes[2].plot(t,frames[name+'_rms'],label=name,lw=.8)
    axes[2].legend()
    axes[2].set_ylabel('RMS (PCM counts)')
    axes[2].set_xlabel('Time from first captured frame (s)')
    for ax in axes:
        ax.grid(alpha=.2)
    fig.savefig(folder/'overview.png',dpi=180)
    plt.close(fig)
if distance:
    x,y,z=np.array(distance).T
    fig,axes=plt.subplots(2,1,sharex=True,figsize=(7,5),layout='constrained')
    for ax,values,label in zip(axes,[y,z],['Mean RSSI (dBm)','Sequence gaps (%)']):
        ax.scatter(x,values)
        ax.set_ylabel(label)
        ax.grid(alpha=.25)
    axes[1].set_xlabel('Separation (m)')
    fig.savefig('results/distance.png',dpi=200)
