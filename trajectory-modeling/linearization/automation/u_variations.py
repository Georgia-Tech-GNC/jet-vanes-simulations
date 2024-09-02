# Call matlab from python to trim the automation data
import matlab.engine
import pandas as pd
import numpy as np
import os
import tqdm

open_rocket_u_data = np.array([40.10438,69.81063,98.16049,124.565,148.1868,168.0207])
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

print(open_rocket_u_data[0])

for second in tqdm.tqdm(range(0, 6)):
    open_rocket_u = open_rocket_u_data[0]
    print(open_rocket_u)

    for i in range(1):
        # Calculating drag for velocity we are starting from (we don't care about moment or lift as they are 0 for aoa = 0)
        original_moment, original_drag, original_lift = eng.get_aero(aoa,open_rocket_u,nargout=3)
        variation_u = open_rocket_u
        percent_drag = 0

        # Incrementing u by 0.5 until variations in aero forces exceed 8%
        while percent_drag < 0.08:
            variation_u += 0.5
            variation_moment, variation_drag, variation_lift = eng.get_aero(aoa,variation_u,nargout=3)
            percent_drag = abs((original_drag - variation_drag)/original_drag)
            print(percent_drag)

        print('variation u =', variation_u)
        
        



    
    
