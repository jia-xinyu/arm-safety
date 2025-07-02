#!/usr/bin/python3
# Plot joint commands and measurements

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
		q_des 	= [[] for _ in range(7)]
		q_data 	= [[] for _ in range(7)]
		v_des 	= [[] for _ in range(7)]
		v_data 	= [[] for _ in range(7)]
		tau_ff 	= [[] for _ in range(7)]
		tau_des = [[] for _ in range(7)]
		tau_data = [[] for _ in range(7)]

		for row in rows:
			num.append(float(row[0]))
			for i in range(7):
				q_des[i].append(float(row[i + 1]))       	# q_des_1 ~ q_des_7
				q_data[i].append(float(row[i + 1+7]))      	# q_data_1 ~ q_data_7
				v_des[i].append(float(row[i + 1+7*2]))      # v_des_1 ~ v_des_7
				v_data[i].append(float(row[i + 1+7*3]))     # v_data_1 ~ v_data_7
				tau_ff[i].append(float(row[i + 1+7*4]))     # tau_ff_1 ~ tau_ff_7
				tau_des[i].append(float(row[i + 1+7*5]))    # tau_des_1 ~ tau_des_7
				tau_data[i].append(float(row[i + 1+7*6]))   # tau_data_1 ~ tau_data_7

	# ------------------- Joint position -------------------
	fig1 = plt.figure(figsize = (12,6))

	# Plot q_cmd, q_data
	def plotPos(n, num, q_des, q_data):
		ax = plt.subplot(2,4,n)
		ax.plot(num, q_des, color='blue', label=join('q_des_'+str(n)) )
		ax.plot(num, q_data, color='green', label=join('q_data_'+str(n)) )
		plt.xlabel('Time (s)')
		plt.ylabel('Position (rad)')
		ax.grid(True)
		ax.legend(loc='upper right')
	
	for i in range(7):
  		plotPos(i+1, num, q_des[i], q_data[i])

	# ------------------- Joint velocity -------------------
	fig2 = plt.figure(figsize = (12,6))

	# Plot v_cmd, v_data
	def plotVel(n, num, v_des, v_data):
		ax = plt.subplot(2,4,n)
		ax.plot(num, v_des, color='darkorange', label=join('v_des_'+str(n)) )
		ax.plot(num, v_data, color='teal', label=join('v_data_'+str(n)) )
		plt.xlabel('Time (s)')
		plt.ylabel('Velocity (rad/s)')
		ax.grid(True)
		ax.legend(loc='upper right')
	
	for i in range(7):
  		plotVel(i+1, num, q_des[i], q_data[i])
	
	# -------------------- Joint torque --------------------
	fig3 = plt.figure(figsize = (12,6))

	# Plot tau_ff, tau_des, tau_data
	def plotTorque(n, num, tau_ff, tau_des, tau_data):
		ax = plt.subplot(2,4,n)
		ax.plot(num, tau_ff, color='blueviolet', label=join('tau_ff_'+str(n)) )
		ax.plot(num, tau_des, color='red', label=join('tau_des_'+str(n)) )
		# ax.plot(num, tau_data, color='magenta', label=join('tau_data_'+str(n)) )
		plt.xlabel('Time (s)')
		plt.ylabel('Torque (N.m)')
		ax.grid(True)
		ax.legend(loc='upper right')
	
	for i in range(7):
  		plotTorque(i+1, num, tau_ff[i], tau_des[i], tau_data[i])
		

if __name__ == "__main__":
    create_figures()
    plt.show()
    # fig.savefig('data.png')
    # plt.close(fig)
