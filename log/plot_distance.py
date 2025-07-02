#!/usr/bin/python3
# Plot the minimum distance to obstacles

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
		dist_idx = []; dist_min = []; dist_relax = []
		distance	= [[] for _ in range(10)]
		p_obs		= [[] for _ in range(3)]
		iter_admm = [];	sol_time = []

		for row in rows:
			num.append(float(row[0]))
			dist_idx.append(float(row[1 +7*9+5]))
			dist_min.append(float(row[2 +7*9+5]))
			dist_relax.append(float(row[3 +7*9+5]))
			
			# distance_1 ~ distance_10
			for i in range(10):
				distance[i].append(float(row[i + 1+7*9+8]))

			# (p_traj) p_obs_x, p_obs_y, p_obs_z
			for i in range(3):
				if float(row[1 +7*9+18+9]) == 100:
					p_obs[i].append(0.)		# intial far position
				else:
					p_obs[i].append(float(row[i + 1+7*9+18+3]))

			# (F_traj, F_est, F_data) Solution
			iter_admm.append(float(row[1 +7*9+18+3*2+6*3]))
			sol_time.append(float(row[2 +7*9+18+3*2+6*3]))

		start_idx = 100
		print('Compute from the index:', start_idx)

		# Min distance (remove starting data)
		min_d = np.min( np.array(distance[5][start_idx:]) )	# for fddp
		# min_d = np.min( np.array(dist_min[start_idx:]) )	# for admm
		print(f'Min distance: {min_d:.4f}')

		# Average time & Max time (remove starting data)
		avg_time = np.mean( np.array(sol_time[start_idx:]) )
		max_time = np.max( np.array(sol_time[start_idx:]) )
		print(f'Avg time: {avg_time:.4f}, Max time: {max_time:.4f}')

		# Average iteration (remove 0 data)
		first_non_zero = next((i for i, x in enumerate(iter_admm) if x != 0), None)
		avg_iter = np.mean( np.array(iter_admm[first_non_zero:]) )
		print('Avg iteration:', avg_iter, 'from the index:', first_non_zero)


	# -------------------- Distance --------------------
	fig1 = plt.figure(figsize = (8,8))

	# [1] Plot the distance
	ax1 = plt.subplot(4,1,1)
	colors = ['blue', 'brown', 'coral', 'blueviolet', 'limegreen',
		   		'deepskyblue', 'red', 'dimgrey', 'black', 'green']
	for i in range(10):
		ax1.plot(num, distance[i], color=colors[i], label='distance_'+str(i+1))
	plt.xlabel('Time (s)')
	plt.ylabel('Distance (m)')
	ax1.grid(True)
	ax1.legend(loc='upper right')

	# [2] Plot the min distance and relaxation coefficient
	ax2 = plt.subplot(4,1,2)
	ax2.plot(num, dist_min, color='magenta', label=f'dmin (m): {min_d:.4f}')
	ax2.plot(num, dist_relax, color='dimgrey', label='relax coeff (1->0)')
	plt.xlabel('Time (s)')
	ax2.grid(True)
	ax2.legend(loc='upper right')

	# [3] Plot the index
	ax3 = plt.subplot(4,1,3)
	ax3.plot(num, dist_idx, color='black', label='index (0-6)')
	plt.xlabel('Time (s)')
	ax3.grid(True)
	ax3.legend(loc='upper right')

	# [4] Plot the obstacle position
	ax4 = plt.subplot(4,1,4)
	colors = ['red', 'green', 'blue']
	labels = ['p_obs_x', 'p_obs_y', 'p_obs_z']
	for i in range(3):
		ax4.plot(num, p_obs[i], color=colors[i], label=labels[i])
	plt.xlabel('Time (s)')
	plt.ylabel('Position (m)')
	ax4.grid(True)
	ax4.legend(loc='upper right')

	# -------------------- Solution --------------------
	fig2 = plt.figure(figsize = (8,6))

	# [1] Plot the ADMM iteration
	ax1 = plt.subplot(2,1,1)
	ax1.plot(num, iter_admm, color='red', label=f'avg iter: {avg_iter:.4f}')
	plt.xlabel('Time (s)')
	plt.ylabel('ADMM iteration')
	ax1.grid(True)
	ax1.legend(loc='upper right')

	# [2] Plot the solution time
	ax2 = plt.subplot(2,1,2)
	ax2.plot(num, sol_time, color='red', label=f'avg time (s): {avg_time:.4f}')
	ax2.axhline(y=max_time, color='black', linestyle='--', label=f'max time (s): {max_time:.4f}')
	plt.xlabel('Time (s)')
	plt.ylabel('Solution time (s)')
	ax2.grid(True)
	ax2.legend(loc='upper right')


if __name__ == "__main__":
    create_figures()
    plt.show()
    # fig.savefig('data.png')
    # plt.close(fig)
