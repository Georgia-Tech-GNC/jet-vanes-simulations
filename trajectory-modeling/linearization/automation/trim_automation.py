# Call matlab from python to trim the automation data
import matlab.engine
import pandas as pd
import os
import matlab_edit
import time

# Read the data.
data = pd.read_csv('trim_point_data.csv').dropna()

# Assign columns to arrays 
second = data['Second'].values
variation = data['Variation'].values
u = data['u (body-x velocity) (m/s)'].values
q = data['q (angular vel body-y) (rad/s)'].values
q0 = data['q0'].values
q2 = data['q2'].values
pitch_moment = data['Pitch Moment (Nm)'].values
thrust = data['Thrust (N)'].values

# Get the path of linearization folder.
path = os.path.join(os.getcwd(), '..')

results = []

for i in range(len(second)):
    # Start the matlab engine.
    print('Starting matlab engine...')
    eng = matlab.engine.start_matlab()
    eng.addpath(path)
    print('Matlab engine started.')

    temp_results = []

    # Update the matlab files with the corresponding values.
    matlab_edit.edit_PB_rocket_model(path, second[i])
    matlab_edit.edit_trim_PB_rocket_model(path, second[i], variation[i], u[i], q[i], q0[i], q2[i], pitch_moment[i], thrust[i])
    matlab_edit.edit_cost_PB_rocket_model(path, second[i], variation[i], u[i], q0[i], q2[i], q[i], thrust[i])

    # Call matlab to trim the data and retrieving trimmed values
    print(f'\nTrimming {second[i]}.{variation[i]}')
    eng.run('trim_PB_rocket_model',nargout=0)

    ZStar = eng.workspace['ZStar']
    ZStar = [item[0] for item in ZStar]
    f0 = eng.workspace['f0']
    XdotStar = eng.workspace['XdotStar']

    temp_results.append([f'{second[i]}.{variation[i]}', f0, XdotStar, *ZStar])
    results += temp_results

    # Clear the matlab engine.
    eng.quit()

# Save the trimmed data.
out_data = pd.DataFrame(results)
out_data.columns = ['Trim Point ID','Cost Function','Actual xdot','Actual u', 'Actual v', 'Actual w', 'Actual p', 'Actual q', 'Actual r', 'Actual q0', 'Actual q1', 'Actual q2', 'Actual q3', 'Actual M_roll', 'Actual M_pitch', 'Actual Thrust']
out_data.to_csv('trimmed_data.csv', index=False)


  