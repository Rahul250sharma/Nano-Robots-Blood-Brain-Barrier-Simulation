#!/usr/bin/env python3
"""
Nanobot Keyboard Controller — ROS 2 Jazzy
Simulation stays PAUSED until first W keypress.
"""
import rclpy, json, sys, tty, termios, threading, os
from rclpy.node import Node
from std_msgs.msg import String

STEP_NORMAL = 0.22
STEP_FINE   = 0.07   # near BBB


def get_key(old_settings):
    tty.setraw(sys.stdin.fileno())
    key = sys.stdin.read(1)
    if key == '\x1b':
        k2 = sys.stdin.read(1)
        k3 = sys.stdin.read(1)
        if k2 == '[':
            if k3 == 'C': key = 'RIGHT'
            elif k3 == 'D': key = 'LEFT'
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
    return key


class KeyboardController(Node):
    def __init__(self):
        super().__init__("bbb_robot_controller")
        self.pub  = self.create_publisher(String, "/bbb/robot_cmd", 10)
        self.sub  = self.create_subscription(
            String, "/bbb/sim_state", self._on_state, 10)

        self.arc_pos   = 0.0
        self.bbb_arc   = 15.0
        self.total_arc = 20.0
        self.mT_req    = 50.0
        self.seg_name  = "—"
        self.delivered = False
        self.adhesion  = False
        self.started   = False
        self.diameter  = 8.0
        self.viscosity = 3.5
        self.pressure  = 120.0

        self.running = True
        self.kb_thread = threading.Thread(
            target=self._kb_loop, daemon=True)
        self.kb_thread.start()

    def _on_state(self, msg):
        try:
            s = json.loads(msg.data)
            self.arc_pos   = s.get("arc_pos", 0.0)
            self.bbb_arc   = s.get("bbb_arc", 15.0)
            self.mT_req    = s.get("mT_required", 50.0)
            self.seg_name  = s.get("seg_name", "—")
            self.delivered = s.get("delivered", False)
            self.diameter  = s.get("diameter", 8.0)
            self.viscosity = s.get("viscosity", 3.5)
            self.pressure  = s.get("pressure", 120.0)
        except Exception:
            pass

    def _print_ui(self, action_msg=""):
        os.system("clear")
        pct   = int(self.arc_pos / max(self.total_arc, 0.01) * 100)
        bar   = "█" * (pct//5) + "░" * (20 - pct//5)
        dist  = abs(self.arc_pos - self.bbb_arc)
        at_bbb = dist < 0.5

        print("╔══════════════════════════════════════════════════╗")
        print("║         NANOBOT VASCULAR NAVIGATION              ║")
        print("╠══════════════════════════════════════════════════╣")
        print(f"║  Segment  : {self.seg_name:<36}║")
        print(f"║  Diameter : {self.diameter:<5}mm   Viscosity: {self.viscosity} mPa·s  ║")
        print(f"║  Pressure : {self.pressure:<8}mmHg  mT Required: {self.mT_req:.1f} mT  ║")
        print(f"║  Progress : [{bar}] {pct}%        ║")
        print(f"║  BBB dist : {dist:.2f} units  {'<<< AT BBB >>>' if at_bbb else ''}{'DELIVERED!' if self.delivered else ''}       ║")
        print("╠══════════════════════════════════════════════════╣")
        print("║  W / →    : Move Forward                         ║")
        print("║  S / ←    : Move Backward                        ║")
        print("║  SPACE    : Toggle Adhesion (hold position)       ║")
        print("║  E        : Emit Biochemical Key  (at BBB only)  ║")
        print("║  C        : Cross BBB             (after E)       ║")
        print("║  Q        : Quit                                  ║")
        print("╠══════════════════════════════════════════════════╣")
        status = "RUNNING" if self.started else ">>> PRESS W TO START <<<"
        adh    = "ON  (holding)" if self.adhesion else "OFF"
        print(f"║  Status   : {status:<38}║")
        print(f"║  Adhesion : {adh:<38}║")
        if action_msg:
            print(f"║  > {action_msg:<46}║")
        print("╚══════════════════════════════════════════════════╝")

    def _kb_loop(self):
        settings = termios.tcgetattr(sys.stdin)
        self._print_ui()
        try:
            while self.running and rclpy.ok():
                key = get_key(settings)
                self._handle(key)
        except Exception as e:
            print(f"Keyboard error: {e}")
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

    def _handle(self, key):
        if self.delivered:
            self._print_ui("Simulation complete! Payload delivered.")
            return

        mT    = self.mT_req * 1.1
        near  = abs(self.arc_pos - self.bbb_arc) < 0.5
        step  = STEP_FINE if near else STEP_NORMAL

        if key in ('w', 'W', 'RIGHT'):
            if not self.started:
                self.started = True
            self._send("move", step, mT)
            self._print_ui(
                f"Moving FORWARD  [{self.seg_name}]  mT={mT:.0f}")

        elif key in ('s', 'S', 'LEFT'):
            self._send("move", -step, mT)
            self._print_ui(f"Moving BACKWARD  [{self.seg_name}]")

        elif key == ' ':
            self.adhesion = not self.adhesion
            self._send("move", 0.0, mT)
            self._print_ui(
                f"Adhesion {'ENABLED' if self.adhesion else 'DISABLED'}")

        elif key in ('e', 'E'):
            dist = abs(self.arc_pos - self.bbb_arc)
            if dist < 0.5:
                self._send_action("emit_key", mT)
                self._print_ui("Emitting biochemical key at BBB...")
            else:
                self._print_ui(
                    f"NOT at BBB! Move {dist:.2f} units closer first")

        elif key in ('c', 'C'):
            dist = abs(self.arc_pos - self.bbb_arc)
            if dist < 0.5:
                self._send_action("cross", mT)
                self._print_ui("Crossing BBB!")
            else:
                self._print_ui(
                    f"NOT at BBB! Move {dist:.2f} units closer first")

        elif key in ('q', 'Q', '\x03'):
            print("\nShutting down...")
            self.running = False
            rclpy.shutdown()

    def _send(self, action, delta, mT):
        m = String()
        m.data = json.dumps({
            "action":     action,
            "delta":      round(delta, 3),
            "adhesion":   self.adhesion,
            "key":        "",
            "mT_applied": round(mT, 2),
        })
        self.pub.publish(m)

    def _send_action(self, action, mT):
        m = String()
        m.data = json.dumps({
            "action":     action,
            "delta":      0.0,
            "adhesion":   True,
            "key":        "pH_7.4_adenosine",
            "mT_applied": round(mT, 2),
        })
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
