"""Generate reviewable measured-vs-issued traces after ROS/PhysX validation."""
from pathlib import Path
import csv,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUTPUT=Path(__file__).resolve().parents[2]/'analysis/sim2real'

def read(name):
    with (OUTPUT/(name+'_trace.csv')).open() as stream:return list(csv.DictReader(stream))
def column(rows,key):return np.array([float(r[key]) for r in rows])

def main():
    rows=read('motion');t=column(rows,'sim_time_s');fig,axes=plt.subplots(7,2,figsize=(13,14),sharex=True)
    for k in range(7):
        for j,side in enumerate(['left','right']):
            name=f'openarm_{side}_joint{k+1}';ax=axes[k,j]
            ax.plot(t,column(rows,'cmd_'+name),label='issued target',linewidth=1,alpha=.8)
            ax.plot(t,column(rows,name),label='measured',linewidth=1)
            ax.set_ylabel(f'{side} J{k+1} [rad]');ax.grid(alpha=.25)
    axes[0,0].legend();axes[-1,0].set_xlabel('Simulation time [s]');axes[-1,1].set_xlabel('Simulation time [s]')
    fig.suptitle('ROS ros2_control commands vs PhysX joint measurements');fig.tight_layout()
    fig.savefig(OUTPUT/'arm_tracking.png',dpi=150);plt.close(fig)
    rows=read('base');t=column(rows,'sim_time_s');fig,axes=plt.subplots(1,2,figsize=(12,5))
    axes[0].plot(column(rows,'truth_x'),column(rows,'truth_y'),label='physical ground truth')
    axes[0].plot(column(rows,'odom_x'),column(rows,'odom_y'),'--',label='wheel odometry')
    axes[0].set_aspect('equal',adjustable='datalim');axes[0].set_xlabel('x [m]');axes[0].set_ylabel('y [m]');axes[0].legend()
    for side in ['fr','fl','rl','rr']:axes[1].plot(t,column(rows,'vel_'+side+'_wheel_joint'),label=side)
    axes[1].set_xlabel('Simulation time [s]');axes[1].set_ylabel('Measured wheel velocity [rad/s]');axes[1].legend()
    for ax in axes:ax.grid(alpha=.25)
    fig.tight_layout();fig.savefig(OUTPUT/'base_odometry_and_wheels.png',dpi=150);plt.close(fig)
    print('VALIDATION_PLOTS_WRITTEN',OUTPUT)

if __name__=='__main__':main()
