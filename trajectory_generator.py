import numpy as np
import matplotlib.pyplot as plt
from scipy.interpolate import CubicSpline

class TrajectoryGenerator:
    def __init__(self, path, average_speed=1.0):
        # Pre-process path to remove consecutive duplicates which cause Spline errors
        raw_path = np.array(path)
        if len(raw_path) > 1:
            # Keep the first point, then only keep points that are far enough from the previous kept point
            clean_path = [raw_path[0]]
            for i in range(1, len(raw_path)):
                if np.linalg.norm(raw_path[i] - clean_path[-1]) > 1e-4:
                    clean_path.append(raw_path[i])
            self.path = np.array(clean_path)
        else:
            self.path = raw_path

        self.average_speed = average_speed
        self.timestamps, self.trajectory_func = self._generate_spline()

    def _generate_spline(self):
        # Calculate distances between consecutive points
        diffs = np.diff(self.path, axis=0)
        dists = np.linalg.norm(diffs, axis=1)
        
        # Calculate cumulative distance
        cum_dist = np.insert(np.cumsum(dists), 0, 0.0)
        
        # Calculate time points based on average speed
        total_time = cum_dist[-1] / self.average_speed
        timestamps = cum_dist / self.average_speed
        
        # Cubic Spline interpolation
        cs = CubicSpline(timestamps, self.path, bc_type='natural')
        
        return timestamps, cs

    def generate(self, dt=0.01):
        """
        Generate trajectory points with time step dt.
        """
        t_max = self.timestamps[-1]
        t_eval = np.arange(0, t_max + dt, dt)
        
        # Evaluate spline at t_eval
        trajectory_points = self.trajectory_func(t_eval)
        
        return t_eval, trajectory_points

    def plot_trajectory(self, t_eval, trajectory_points):
        """
        Plot x, y, z trajectories over time alongside original path points.
        """
        fig, axs = plt.subplots(3, 1, figsize=(8, 10), sharex=True)
        
        labels = ['x [m]', 'y [m]', 'z [m]']
        
        for i in range(3):
            # Plot generated smooth trajectory
            axs[i].plot(t_eval, trajectory_points[:, i], label='Trajectory', color='b')
            
            # Plot original path points
            # We use self.timestamps for the x-axis (time) of path points
            axs[i].plot(self.timestamps, self.path[:, i], 'r*', markersize=10, label='Path Points')
            
            axs[i].set_ylabel(labels[i])
            axs[i].grid(True)
            if i == 0:
                axs[i].legend()
        
        axs[2].set_xlabel('Time [s]')
        plt.suptitle('Trajectory Generation Results')
        plt.tight_layout()
        plt.show()

