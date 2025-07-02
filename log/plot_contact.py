#!/usr/bin/python3
# Plot the external torque of joints

import sys
import matplotlib.pyplot as plt
import numpy as np
from os.path import dirname, join, abspath

def create_figures():
	# Check if at least one argument is provided
	if len(sys.argv) < 2:
		print("Please provide at least one argument.")
		print("Usage: plot_xxx.py [sim|hw]")
		return

	# Get the argument [sim|hw]
	command = sys.argv[1]
	input_path = join(dirname(abspath(__file__)), 'data/')
	if command == 'sim':
		input_csv = input_path + 'sim_data.csv'
		print("Parse simulation data...")
	elif command == 'hw':
		input_csv = input_path + 'hw_data.csv'
		print("Parse hardware data...")
	else:
		print(f"Unknown command: {command}")
		print("Usage: plot_xxx.py [sim|hw]")
		return
		
	with open(input_csv) as file:
		rows = np.loadtxt(file, dtype=str, delimiter='\t')

		num = []
		valid_count = []; index = []
		residual	= [[] for _ in range(7)]
		tau_ext		= [[] for _ in range(7)]
		fc_ext		= [[] for _ in range(3)]
		f_norm = []

		for row in rows:
			num.append(float(row[0]))

			valid_count.append(float(row[1 +7*7]))
			index.append(float(row[2 +7*7]))

			# residual_1 ~ residual_7
			for i in range(7):
				residual[i].append(float(row[i + 1+7*7+2]))

			# tau_ext_1 ~ tau_ext_7
			for i in range(7):
				tau_ext[i].append(float(row[i + 1+7*8+2]))
				
			# fc_ext_x, y, z
			for i in range(3):
				fc_ext[i].append(float(row[i + 1+7*9+2]))

			# norm
			f = np.array([	float(row[1 +7*9+2]), \
				 			float(row[2 +7*9+2]), \
							float(row[3 +7*9+2])])
			f_norm.append(np.linalg.norm(f))


	# -------------------- Joint torque --------------------
	fig = plt.figure(figsize = (10,8))

	# [1] Plot the residual (before threshold)
	ax1 = plt.subplot(4,1,1)
	colors = ['blue', 'brown', 'coral', 'blueviolet', 'limegreen', 'deepskyblue', 'red']
	for i in range(7):
		ax1.plot(num, residual[i], color=colors[i], label='residual_'+str(i+1))
	plt.xlabel('Time (s)')
	plt.ylabel('Torque (N.m)')
	ax1.grid(True)
	ax1.legend(loc='upper right')

	# [2] Plot the external torque (after threshold)
	ax2 = plt.subplot(4,1,2)
	colors = ['blue', 'brown', 'coral', 'blueviolet', 'limegreen', 'deepskyblue', 'red']
	for i in range(7):
		ax2.plot(num, tau_ext[i], color=colors[i], label='tau_ext_'+str(i+1))
	plt.xlabel('Time (s)')
	plt.ylabel('Torque (N.m)')
	ax2.grid(True)
	ax2.legend(loc='upper right')

	# [3] Plot the contact force
	ax3 = plt.subplot(4,1,3)
	ax3.plot(num, f_norm, color='dimgrey', label='||f||')
	colors = ['red', 'green', 'blue']
	labels = ['fc_ext_x', 'fc_ext_y', 'fc_ext_z']
	for i in range(3):
		ax3.plot(num, fc_ext[i], color=colors[i], label=labels[i])
	plt.xlabel('Time (s)')
	plt.ylabel('Force (N)')
	ax3.grid(True)
	ax3.legend(loc='upper right')

	# [4] Plot the collision index
	ax4 = plt.subplot(4,1,4)
	ax4.plot(num, index, color='black', label='index (0-6)')
	ax4.plot(num, valid_count, color='magenta', label='valid_count')
	plt.xlabel('Time (s)')
	ax4.grid(True)
	ax4.legend(loc='upper right')


if __name__ == "__main__":
    create_figures()
    plt.show()
    # fig.savefig('data.png')
    # plt.close(fig)
