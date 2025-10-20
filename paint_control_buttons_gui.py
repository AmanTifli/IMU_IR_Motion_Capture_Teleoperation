import sys
import subprocess
from PyQt5.QtWidgets import QApplication, QWidget, QVBoxLayout, QPushButton, QSizePolicy


class TeleopControlApp(QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Teleop Control Panel")
        self.setGeometry(200, 200, 400, 500)

        layout = QVBoxLayout()
        layout.setSpacing(10)
        layout.setContentsMargins(10, 10, 10, 10)

        # Helper to create large expanding buttons
        def create_button(label, service_name):
            btn = QPushButton(label)
            btn.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
            btn.setStyleSheet("""
                QPushButton {
                    font-size: 20px;
                    padding: 20px;
                }
            """)
            btn.clicked.connect(lambda: self.call_service(service_name))
            return btn

        # Create buttons
        self.btn_depth = create_button("📏  Depth Mode Control", "/teleopctl_depth")
        self.btn_paint = create_button("🎨  Paint Mode Control", "/teleopctl_paint")
        self.btn_free = create_button("🕹️  Free Mode Control", "/teleopctl_free")
        self.btn_toggle = create_button("🟢  Toggle Paint Gun", "/toggle_painting")

        # Add to layout (equal stretch)
        layout.addWidget(self.btn_depth, stretch=1)
        layout.addWidget(self.btn_paint, stretch=1)
        layout.addWidget(self.btn_free, stretch=1)
        layout.addWidget(self.btn_toggle, stretch=1)

        self.setLayout(layout)

    def call_service(self, service_name):
        cmd = ["ros2", "service", "call", service_name, "std_srvs/srv/Trigger", "{}"]
        try:
            subprocess.Popen(cmd)
            print(f"[INFO] Sent service call to {service_name}")
        except Exception as e:
            print(f"[ERROR] Failed to call {service_name}: {e}")


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = TeleopControlApp()
    window.show()
    sys.exit(app.exec_())

