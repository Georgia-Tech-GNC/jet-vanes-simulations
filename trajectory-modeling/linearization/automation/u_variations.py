# Call matlab from python to trim the automation data
import matlab.engine
import pandas as pd
import numpy as np
import os

'''
open_rocket_u_data = np.array([
                                34.85265,
                                64.518395,
                                92.51062,
                                118.858965,
                                142.482235,
                                162.668405,
                                177.93177,
                                187.39377,
                                191.08737,
                                189.594635,
                                183.51644,
                                174.529915]) # in m/s, already scaled 95%
'''
open_rocket_u_data = np.array([
                                107.524,
                                155.286,
                                136.754,
                                120.342,
                                105.54,
                                91.976
])
open_rocket_u_data *= 0.95
open_rocket_u_data = open_rocket_u_data*3.28024 # Conversion in ft/s

# Get the path of linearization folder.
path = os.path.join(os.getcwd(), '..')

# Start the matlab engine.
print('Starting matlab engine...')
eng = matlab.engine.start_matlab()
eng.addpath(path)
print('Matlab engine started.')

# Angle of attack is assumed to be 0 
aoa = 0

data = []
index = 3

for second in range(0, 6):
    print(f'\nCalculating for second: {second+1}')

    temp_list = np.zeros(7)
    open_rocket_u = open_rocket_u_data[second]
    temp_list[index] = open_rocket_u
    upper_u, lower_u = open_rocket_u, open_rocket_u

    for i in range(1,4):
        # Calculating drag for velocity we are starting from (we don't care about moment or lift as they are 0 for aoa = 0)
        moment, upper_drag, lift = eng.get_aero(float(aoa), float(upper_u), nargout=3)
        moment, lower_drag, lift = eng.get_aero(float(aoa), float(lower_u), nargout=3)
        upper_percent_drag = 0
        lower_percent_drag = 0

        upper_index = index + i
        lower_index = index - i

        # Incrementing u by 0.5 until variations in aero forces exceed 8%
        while upper_percent_drag < 0.08:
            upper_u += 0.1
            variation_moment, variation_drag, variation_lift = eng.get_aero(float(aoa), float(upper_u), nargout=3)
            upper_percent_drag = abs((variation_drag - upper_drag) / upper_drag)

        print('upper_percent_drag = ', upper_percent_drag)    
        temp_list[upper_index] = upper_u

        # Same thing on the lower end (we decrease speed this time)
        while lower_percent_drag < 0.08:
            lower_u -= 0.1
            variation_moment, variation_drag, variation_lift = eng.get_aero(float(aoa), float(lower_u), nargout=3)
            lower_percent_drag = abs((variation_drag - lower_drag) / lower_drag)

        print('lower_percent_drag = ', lower_percent_drag)
        temp_list[lower_index] = lower_u

    temp_list = temp_list / 3.28024 # Back to m/s

    # Save each variation separately
    for idx, value in enumerate(temp_list):
        trim_point_id = f"{second + 1}.{idx + 1}"
        data.append([second + 1, idx + 1, trim_point_id, value])

# Convert to DataFrame
out_data = pd.DataFrame(data, columns=["Second", "Variation", "Trim Point", "u"])
out_data.to_csv('u_variations_data.csv', index=False)

print('Data saved to u_variations_data.csv.')
