import csv

# Read the CSV file
filename = 'eval_logs.monitor.csv'  # Change this to your actual filename

l_values = []

with open(filename, 'r') as file:
    csv_reader = csv.reader(file)
    
    for row in csv_reader:
        l = float(row[1])
        
        # Check if l is less than 30
        if l < 30:
            l_values.append(l)

# Calculate average
if l_values:
    average = sum(l_values) / len(l_values)
    print(f"\nAverage of l values (where l < 30): {average:.2f}")
    print(f"Number of rows included: {len(l_values)}")
else:
    print("No rows found where l < 30")