import numpy as np
import matplotlib.pyplot as plt
from point import Point

plt.ion()
fig = None
ax = None
robot_path_plot = None
current_robot_plot = None
_current_sonar_beams = []
_current_detected_objects = []

def initialize_plot():
    global fig, ax
    if fig is None:
        fig = plt.figure(figsize=(12, 10))
        ax = fig.add_subplot(111, projection='3d')
        ax.set(xlabel='X', ylabel='Y', zlabel='Z (Depth)', title='Underwater Robot Real-time Navigation', zlim=[-20, 0])
        ax.view_init(elev=20, azim=-60)
        plt.show(block=False)
        plt.tight_layout()

def plot_graph_3d_matplotlib_only(graph):
    global fig, ax, robot_path_plot, current_robot_plot
    initialize_plot()
    ax.clear()
    ax.set(xlabel='X', ylabel='Y', zlabel='Z (Depth)', title='Underwater Robot Real-time Navigation', zlim=[-20, 0])
    ax.view_init(elev=20, azim=-60)
    nodes_x, nodes_y, nodes_z = [], [], []
    for vertex in graph:
        point = vertex.get_point()
        nodes_x.append(point.x); nodes_y.append(point.y); nodes_z.append(point.z)
    ax.scatter(nodes_x, nodes_y, nodes_z, c='blue', s=100, label='Mapping Points', edgecolors='black', alpha=0.8)

    for node_id, current_v in enumerate(graph):
        p1 = current_v.get_point()
        ax.text(p1.x, p1.y, p1.z, f' {node_id}', color='black', fontsize=12, ha='left', va='bottom')

        if current_v.get_ptr1():
            p2 = current_v.get_ptr1().get_point()
            ax.plot([p1.x, p2.x], [p1.y, p2.y], [p1.z, p2.z], color='green', linestyle='-', linewidth=2.0, alpha=0.8, label='ptr1' if node_id == 0 else "")
        if current_v.get_ptr2():
            p2 = current_v.get_ptr2().get_point()
            ax.plot([p1.x, p2.x], [p1.y, p2.y], [p1.z, p2.z], color='red', linestyle='--', linewidth=1.5, alpha=0.7, label='ptr2' if node_id == 0 else "")
        for neighbor_v in current_v.get_neighbors():
            if neighbor_v not in [current_v.get_ptr1(), current_v.get_ptr2()]:
                p2 = neighbor_v.get_point()
                ax.plot([p1.x, p2.x], [p1.y, p2.y], [p1.z, p2.z], color='gray', linestyle=':', linewidth=0.5, alpha=0.5, label='Neighbors' if node_id == 0 else "")

    if graph:
        start_p = graph[0].get_point(); end_p = graph[-1].get_point()
        ax.scatter([start_p.x], [start_p.y], [start_p.z], c='lime', s=250, marker='o', label='Start Point', edgecolors='black', zorder=10)
        ax.scatter([end_p.x], [end_p.y], [end_p.z], c='purple', s=250, marker='X', label='End Point', edgecolors='black', zorder=10)

    if nodes_x and nodes_y and nodes_z:
        ax.set_xlim([min(nodes_x) - 2, max(nodes_x) + 2])
        ax.set_ylim([min(nodes_y) - 2, max(nodes_y) + 2])
        ax.set_zlim([min(nodes_z) - 2 if min(nodes_z) < 0 else -10, max(0, max(nodes_z) + 2)])
    else:
        ax.set_xlim([-10, 10]); ax.set_ylim([-10, 10]); ax.set_zlim([-10, 0])

    handles, labels = ax.get_legend_handles_labels()
    by_label = dict(zip(labels, handles)); ax.legend(by_label.values(), by_label.keys(), loc='upper left')

    robot_path_plot, = ax.plot([], [], [], 'o-', color='orange', markersize=5, linewidth=2, label='Robot Path')
    current_robot_plot, = ax.plot([], [], [], 'o', color='magenta', markersize=12, label='Robot Position', markeredgecolor='black', zorder=11)
    plt.draw(); plt.pause(0.1)
    return fig, ax

def update_robot_position_on_plot(current_pos, path_history):
    global robot_path_plot, current_robot_plot, fig, ax
    if not fig or not ax: return print("Graph not initialized. Call plot_graph_3d_matplotlib_only first.")
    robot_path_plot.set_data([p.x for p in path_history], [p.y for p in path_history])
    robot_path_plot.set_3d_properties([p.z for p in path_history])
    current_robot_plot.set_data([current_pos.x], [current_pos.y])
    current_robot_plot.set_3d_properties([current_pos.z])
    plt.draw(); plt.pause(0.001)

def finalize_plot():
    global fig
    if fig:
        print("\n--- Simulation Finished ---\nPress any key (or close the window) to exit.")
        plt.ioff(); plt.show()

def plot_sonar_beams(robot_position: 'Point', robot_heading_deg: float, sonar_results: list):
    global ax, _current_sonar_beams, _current_detected_objects
    if ax is None: return print("Warning: Axes object (ax) is not available. Cannot plot sonar beams.")


    for beam in _current_sonar_beams:
        if beam in ax.lines: beam.remove()
    for obj in _current_detected_objects:
        if obj in ax.collections: obj.remove()
    _current_sonar_beams = []; _current_detected_objects = []

    handles, labels = ax.get_legend_handles_labels(); by_label = dict(zip(labels, handles))

    for result in sonar_results:
        distance = min(result['distance_m'], 1.5)
        abs_h_angle_rad = np.radians(robot_heading_deg + result['horizontal_angle_offset_deg'])
        v_angle_rad = np.radians(result['vertical_angle_offset_deg'])

        r = distance * np.cos(v_angle_rad)
        dz = distance * np.sin(v_angle_rad)
        dx = r * np.cos(abs_h_angle_rad); dy = r * np.sin(abs_h_angle_rad)

        end_x = robot_position.x + dx
        end_y = robot_position.y + dy
        end_z = robot_position.z + dz

        beam_label = 'Sonar Beam' if 'Sonar Beam' not in by_label else ""
        beam_line, = ax.plot([robot_position.x, end_x], [robot_position.y, end_y], [robot_position.z, end_z],
                            color='cyan', linestyle=':', linewidth=2.0, alpha=0.6, label=beam_label)
        _current_sonar_beams.append(beam_line)

        obj_params = {
            " פצצה": {'color': 'red', 'marker': 'X', 's': 250, 'edgecolors': 'black', 'linewidths': 1.5, 'label': 'Mine'},
            " גוף אחר": {'color': 'yellow', 'marker': 'o', 's': 100, 'edgecolors': 'grey', 'linewidths': 1, 'label': 'Other Object'}
        }
        if result['identity'] in obj_params:
            params = obj_params[result['identity']]
            obj_label = params['label'] if params['label'] not in by_label else ""
            obj_scatter = ax.scatter(end_x, end_y, end_z, zorder=12, **{k:v for k,v in params.items() if k != 'label'}, label=obj_label)
            _current_detected_objects.append(obj_scatter)

        handles, labels = ax.get_legend_handles_labels(); by_label = dict(zip(labels, handles))

    ax.legend(by_label.values(), by_label.keys(), loc='upper left')
    plt.draw(); plt.pause(0.01)