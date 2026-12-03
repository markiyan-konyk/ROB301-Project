"""
Live bar chart of the Bayes belief /belief (offices 2..12), best office highlighted.

Same structure as the course's labs/lab_3/lab_3/live_plot.py. Run it next to the node:

    ros2 run bayes_localization belief_plot
"""

import os
import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64MultiArray

REDRAW_PERIOD = 0.2   # [s] between redraws
CONFIDENT_P = 0.8
OFFICES = list(range(2, 13))


class BeliefPlot(Node):

    def __init__(self):
        super().__init__('belief_plot')
        self.belief = None
        self.create_subscription(Float64MultiArray, 'belief', self.belief_cb, 10)

    def belief_cb(self, msg):
        if len(msg.data) == len(OFFICES):
            self.belief = list(msg.data)

    def make_figure(self, plt):
        fig, ax = plt.subplots(figsize=(8, 4.5))
        fig.canvas.manager.set_window_title('Bayes localization: belief')
        self.bars = ax.bar(OFFICES, [0.0] * len(OFFICES), color='#9bbbe0')
        ax.axhline(CONFIDENT_P, color='#8a8984', lw=0.8, ls=':')
        ax.set_xticks(OFFICES)
        ax.set_xlabel('office')
        ax.set_ylabel('probability')
        ax.set_ylim(0, 1)
        ax.grid(True, axis='y', alpha=0.3)
        self.title = ax.set_title('waiting for /belief ...')
        fig.tight_layout()
        self.fig = fig
        return fig

    def redraw(self):
        if self.belief is None:
            return
        best = max(range(len(self.belief)), key=lambda i: self.belief[i])
        for i, (bar, p) in enumerate(zip(self.bars, self.belief)):
            bar.set_height(p)
            bar.set_color('#e67e00' if i == best else '#9bbbe0')
        p = self.belief[best]
        self.title.set_text(f'Best guess: office {OFFICES[best]} (p = {p:.2f})'
                            + ('  CONFIDENT' if p > CONFIDENT_P else ''))
        self.fig.canvas.draw_idle()


def main(args=None):
    if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        print('belief_plot: no screen available, live view disabled.')
        return
    import matplotlib.pyplot as plt
    if plt.get_backend().lower() == 'agg':
        print('belief_plot: matplotlib has no window backend, live view disabled.')
        return

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(True))   # close quietly on Ctrl+C
    node = BeliefPlot()
    fig = node.make_figure(plt)
    plt.show(block=False)
    last = 0.0
    try:
        while rclpy.ok() and not stop and plt.fignum_exists(fig.number):
            rclpy.spin_once(node, timeout_sec=0.02)
            now = node.get_clock().now().nanoseconds * 1e-9
            if now - last > REDRAW_PERIOD:
                node.redraw()
                last = now
            plt.pause(0.001)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        plt.close('all')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
