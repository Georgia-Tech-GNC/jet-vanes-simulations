# Call matlab from python to trim the automation data
import matlab.engine

# Create a script to compute 3 * 3.
eng = matlab.engine.start_matlab()

# Script to compute 3 * 3.
with open('trim_automation.m', 'w') as f:
    f.write('function y = trim_automation()\n')
    f.write('    y = 3 * 3;\n')
    f.write('end\n')

# Run the script.
print(eng.trim_automation())
