#!/usr/bin/env python3
"""
Live graph node — plots mT and viscosity as nanobot moves.
Uses matplotlib which works reliably in WSL.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
import matplotlib.animation as animation

class GraphNode(Node):
    def __init__(self):
        super().__init__("graph_node")
        self.sub = self.create_subscription(
            Float32MultiArray, "/bbb/plot_data", self._on_data, 10)
        self.progress  = []
        self.mT_vals   = []
        self.visc_vals = []
        self.pres_vals = []
        self.get_logger().info("Graph node started — matplotlib window opening...")

    def _on_data(self, msg):
        if len(msg.data) >= 4:
            self.progress.append(msg.data[0])   # progress %
            self.mT_vals.append(msg.data[1])     # mT required
            self.visc_vals.append(msg.data[2])   # viscosity
            self.pres_vals.append(msg.data[3])   # pressure
            # Keep last 300 points
            if len(self.progress) > 300:
                self.progress.pop(0)
                self.mT_vals.pop(0)
                self.visc_vals.pop(0)
                self.pres_vals.pop(0)


def main(args=None):
    rclpy.init(args=args)
    node = GraphNode()

    # Setup matplotlib figure with 3 subplots
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 8))
    fig.suptitle('Nanobot Navigation — Live Physics Graph', fontsize=13, fontweight='bold')
    fig.patch.set_facecolor('#0a0a1a')

    for ax in [ax1, ax2, ax3]:
        ax.set_facecolor('#0d1b2a')
        ax.tick_params(colors='white')
        ax.xaxis.label.set_color('white')
        ax.yaxis.label.set_color('white')
        ax.title.set_color('white')
        for spine in ax.spines.values():
            spine.set_edgecolor('#1a3550')

    line1, = ax1.plot([], [], color='#ff4444', linewidth=2, label='mT Required')
    line2, = ax2.plot([], [], color='#ffaa00', linewidth=2, label='Viscosity (mPa·s)')
    line3, = ax3.plot([], [], color='#00ccff', linewidth=2, label='Pressure (mmHg)')

    ax1.set_ylabel('mT Required', color='#ff4444')
    ax1.set_ylim(0, 520)
    ax1.set_title('Magnetic Actuation Required (mT)', color='white')
    ax1.legend(loc='upper right', facecolor='#0d1b2a', labelcolor='white')
    ax1.axhline(y=300, color='#ff4444', linestyle='--', alpha=0.3, linewidth=0.8)
    ax1.axhline(y=100, color='#00ff88', linestyle='--', alpha=0.3, linewidth=0.8)

    ax2.set_ylabel('Viscosity (mPa·s)', color='#ffaa00')
    ax2.set_ylim(3.0, 5.5)
    ax2.set_title('Blood Viscosity', color='white')
    ax2.legend(loc='upper right', facecolor='#0d1b2a', labelcolor='white')

    ax3.set_ylabel('Pressure (mmHg)', color='#00ccff')
    ax3.set_ylim(0, 140)
    ax3.set_xlabel('Navigation Progress (%)', color='white')
    ax3.set_title('Blood Pressure', color='white')
    ax3.legend(loc='upper right', facecolor='#0d1b2a', labelcolor='white')

    # Vessel name annotations on x-axis
    vessel_marks = [
        (0,  'Femoral'), (20, 'Aorta'), (40, 'Arch'),
        (55, 'Carotid'), (70, 'Int.Car'), (80, 'Willis'),
        (90, 'Arteriole'), (98, 'BBB')
    ]
    for pct, name in vessel_marks:
        for ax in [ax1, ax2, ax3]:
            ax.axvline(x=pct, color='#1a3550', linestyle=':', alpha=0.6, linewidth=0.8)
        ax3.text(pct, 5, name, color='#3d6a8a', fontsize=7, rotation=45)

    plt.tight_layout()

    def update(frame):
        rclpy.spin_once(node, timeout_sec=0.0)
        if len(node.progress) < 2:
            return line1, line2, line3

        x = node.progress

        line1.set_data(x, node.mT_vals)
        ax1.set_xlim(max(0, x[0]), max(100, x[-1]+5))

        line2.set_data(x, node.visc_vals)
        ax2.set_xlim(max(0, x[0]), max(100, x[-1]+5))

        line3.set_data(x, node.pres_vals)
        ax3.set_xlim(max(0, x[0]), max(100, x[-1]+5))

        return line1, line2, line3

    ani = animation.FuncAnimation(
        fig, update, interval=100, blit=False, cache_frame_data=False)

    plt.show()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
