import csv

def generate_c_array_from_csv_LQR_gain():
    # Configuration
    csv_file = 'lqr_gains.csv'  # Path to your CSV file
    output_file = 'lqr_gains_data.c'  # Path to the output C file

    # Define number of states and gains based on your system
    NUM_STATES = 2
    NUM_GAINS = 36
    with open(csv_file, 'r') as f:
        reader = csv.reader(f)
        
        # Open the output C file for writing
        with open(output_file, 'w') as out:
            # Write C header
            out.write('#include <stdint.h>\n\n')
            out.write('// Auto-generated LQR gains data\n\n')
            
            out.write('const LQRGainSet lqr_data[] = {\n')
            
            for row in reader:
                # Assuming the first column is time, next 9 are states, and next 36 are gains
                time = row[0]
                states = row[1:NUM_STATES+1]
                gains = row[NUM_STATES+1:NUM_STATES+1+NUM_GAINS]
                
                # Write a C structure for each row
                out.write('    { ')
                out.write(f'{time}, {{ ')  # Time
                out.write(', '.join(states))  # States
                out.write(' }, { ')
                out.write(', '.join(gains))  # Gains
                out.write(' } },\n')
            
            # Close the array
            out.write('};\n\n')
            # Write number of rows for reference
            out.write(f'const int num_lqr_entries = {reader.line_num};\n')

    print(f'C file with LQR gains data generated: {output_file}')

# Run the function to generate the C file
generate_c_array_from_csv_LQR_gain()

def generate_c_array_from_csv_reference():
    # Configuration
    csv_file = 'reference_state.csv'  # Path to your reference state CSV file
    output_file = 'reference_state_data.c'  # Path to the output C file

    # Define number of states based on your system (10 states)
    NUM_STATES = 10
    with open(csv_file, 'r') as f:
        reader = csv.reader(f)
        
        # Open the output C file for writing
        with open(output_file, 'w') as out:
            # Write C header
            out.write('#include <stdint.h>\n\n')
            out.write('// Auto-generated reference state data\n\n')
            
            out.write('const ReferenceState ref_state_data[] = {\n')
            
            for row in reader:
                # Assuming the first column is time, and the next 10 are states
                time = row[0]
                states = row[1:NUM_STATES+1]  # Extract the 10 states

                # Write a C structure for each row
                out.write('    { ')
                out.write(f'{time}, {{ ')  # Time
                out.write(', '.join(states))  # States
                out.write(' } },\n')
            
            # Close the array
            out.write('};\n\n')
            # Write number of rows for reference
            out.write(f'const int num_ref_state_entries = {reader.line_num};\n')

    print(f'C file with reference state data generated: {output_file}')

# Run the function to generate the C file
generate_c_array_from_csv_reference()

