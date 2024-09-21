import pandas as pd
import numpy as np
import os
from collections import Counter

# Read the data.
data = pd.read_csv('trimmed_data_no_yaw.csv').dropna()

# Assign columns to arrays 
second = np.array(data['Second'].values)
variation = np.array(data['Variation'].values)
trim_point = np.array(data['Trim Point ID'].values)
xdot0 = np.array(data['Actual xdot'].values)
u = np.array(data['Actual u'].values)
v = np.array(data['Actual v'].values)
w = np.array(data['Actual w'].values)
p = np.array(data['Actual p'].values)
q = np.array(data['Actual q'].values)
r = np.array(data['Actual r'].values)
q0 = np.array(data['Actual q0'].values)
q1 = np.array(data['Actual q1'].values)
q2 = np.array(data['Actual q2'].values)
q3 = np.array(data['Actual q3'].values)
M_roll = np.array(data['Actual M_roll'].values)
M_yaw = np.array(data['Actual M_yaw'].values)
thrust = np.array(data['Actual Thrust'].values)
gain = np.array(data['K'].values)

x0 = np.column_stack([u, v, w, p, q, r, q0, q1, q2, q3])
u0 = np.column_stack([M_roll, M_yaw, thrust])

path = os.path.join(os.getcwd(), '..')

with open(os.path.join(path, 'LQR_gain_selector_auto.m'), 'w') as f:
    out = f"""
function [K, xdot0, x0, u0]=LQR_gain_selector(x, t)

u = x(1);
v = x(2);
w = x(3);
q3 = x(9);

airspeed = sqrt(u^2 + v^2 + w^2); 

switch t
    case t < 0.5
        K = [0,0,0,0;0,0,0,0];
        xdot0 = [];
        x0 = [];
        u0 = [];
"""
    f.write(out)

for sec in list(dict.fromkeys(second)):
    with open(os.path.join(path, 'LQR_gain_selector_auto.m'), 'a') as f:
        out = f"""

    case t >= {sec - 0.5} && t < {sec + 0.5}
"""
        f.write(out)

    sec_index = np.where(second == sec)[0]
    sec_variation = variation[sec_index]

    print(f"{sec}: {sec_index + 1}")



