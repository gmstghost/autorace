# GDK_BACKEND=x11 /usr/bin/python3 /home/jibak/turtlebot3_ws/src/autorace/autorace/color_picker_copy.py
import os
import numpy as np
import cv2
import tkinter as tk
from tkinter import messagebox

import rclpy                                        # type: ignore
from rclpy.node import Node                         # type: ignore
from sensor_msgs.msg import CompressedImage         # type: ignore

PARAM_FILE = '/home/jibak/turtlebot3_ws/src/autorace/autorace/color_params.py'

class ColorPickerNode(Node):
    def __init__(self, ui_app):
        super().__init__('color_picker_node')
        self.ui = ui_app
        
        self.subscription = self.create_subscription(
            CompressedImage,
            '/csi_camera_1/compressed',
            self.image_callback,
            10
        )
        
        self.current_hsv = None
        
        cv2.namedWindow("blended")
        cv2.setMouseCallback("blended", self.mouse_event)
        
        self.get_logger().info("Color Picker ROS 2 Node Started. Waiting for images...")

    def mouse_event(self, event, x, y, flags, param):
        # 마우스 왼쪽 버튼 클릭 시 현재 선택된 색상의 HSV 범위 업데이트 (기존 범위에 추가)
        if event == cv2.EVENT_FLAG_LBUTTON and self.current_hsv is not None:
            click_hsv = self.current_hsv[y, x]
            c_name = self.ui.current_color.get()
            
            if not self.ui.color_data[c_name]['set']:
                self.ui.color_data[c_name]['min'] = click_hsv.tolist()
                self.ui.color_data[c_name]['max'] = click_hsv.tolist()
                self.ui.color_data[c_name]['set'] = True
            else:
                current_min = np.array(self.ui.color_data[c_name]['min'])
                current_max = np.array(self.ui.color_data[c_name]['max'])
                
                self.ui.color_data[c_name]['min'] = np.minimum(current_min, click_hsv).tolist()
                self.ui.color_data[c_name]['max'] = np.maximum(current_max, click_hsv).tolist()

            self.ui.update_info_label()
            self.get_logger().info(f"Updated {c_name.upper()} HSV | MIN: {self.ui.color_data[c_name]['min']} MAX: {self.ui.color_data[c_name]['max']}")

    def image_callback(self, msg):
        try:
            np_arr = np.frombuffer(msg.data, np.uint8)
            src = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            if src is None:
                return
        except Exception as e:
            self.get_logger().error(f"Failed to decode compressed image: {e}")
            return
        
        self.current_hsv = cv2.cvtColor(src, cv2.COLOR_BGR2HSV)
        
        c_name = self.ui.current_color.get()
        c_data = self.ui.color_data[c_name]
        
        mask = np.zeros(src.shape[:2], dtype=np.uint8)
        if c_data['set']:
            lower = np.array(c_data['min'])
            upper = np.array(c_data['max'])
            mask = cv2.inRange(self.current_hsv, lower, upper)
            
        mask2 = np.zeros_like(src)
        mask2[mask > 0] = [127, 0, 255]

        blended = src.copy()
        blended[mask > 0] = (src[mask > 0] * 0.5 + mask2[mask > 0] * 0.5).astype(np.uint8)
        
        cv2.imshow("blended", blended)
        cv2.waitKey(1)


class ColorPickerUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Color Picker Settings")
        self.root.geometry("300x390")
        
        self.colors = ['red', 'yellow', 'green', 'white', 'blue']
        self.current_color = tk.StringVar(value='red')
        self.current_color.trace('w', self.on_color_change)
        
        self.color_data = {
            'white': {'min': [0,0,0], 'max': [0,0,0], 'set': False},
            'yellow': {'min': [0,0,0], 'max': [0,0,0], 'set': False},
            'red': {'min': [0,0,0], 'max': [0,0,0], 'set': False},
            'green': {'min': [0,0,0], 'max': [0,0,0], 'set': False},
            'blue': {'min': [0,0,0], 'max': [0,0,0], 'set': False}
        }
        
        self.load_params()

        tk.Label(self.root, text="[ 색상 선택 ]", font=("Arial", 12, "bold")).pack(pady=10)
        
        for c in self.colors:
            tk.Radiobutton(self.root, text=c.upper(), variable=self.current_color, value=c).pack(anchor='w', padx=50)

        self.info_label = tk.Label(self.root, text="", fg="blue")
        self.info_label.pack(pady=15)
        self.update_info_label()

        tk.Button(self.root, text="현재 색상 초기화 (Reset)", width=25, command=self.reset_current).pack(pady=5)
        tk.Button(self.root, text="파라미터 파일 저장 (Save)", width=25, command=self.save_params, bg="lightgray").pack(pady=5)
        tk.Button(self.root, text="종료 (Quit)", width=25, command=self.root.quit).pack(pady=5)

    def on_color_change(self, *args):
        self.update_info_label()

    def load_params(self):
        if os.path.exists(PARAM_FILE):
            namespace = {}
            try:
                with open(PARAM_FILE, 'r') as f:
                    exec(f.read(), namespace)
                
                # 기존 color_params.py 파일의 numpy 배열 값을 불러와 GUI에 매핑
                if 'MIN_WHI_LINE' in namespace:
                    self.color_data['white']['min'] = namespace['MIN_WHI_LINE'].tolist()
                    self.color_data['white']['max'] = namespace['MAX_WHI_LINE'].tolist()
                    self.color_data['white']['set'] = True
                    
                if 'MIN_YEL_LINE' in namespace:
                    self.color_data['yellow']['min'] = namespace['MIN_YEL_LINE'].tolist()
                    self.color_data['yellow']['max'] = namespace['MAX_YEL_LINE'].tolist()
                    self.color_data['yellow']['set'] = True
                    
                if 'MIN_RED_HSV' in namespace:
                    self.color_data['red']['min'] = namespace['MIN_RED_HSV'].tolist()
                    self.color_data['red']['max'] = namespace['MAX_RED_HSV'].tolist()
                    self.color_data['red']['set'] = True
                    
                if 'MIN_GRE_HSV' in namespace:
                    self.color_data['green']['min'] = namespace['MIN_GRE_HSV'].tolist()
                    self.color_data['green']['max'] = namespace['MAX_GRE_HSV'].tolist()
                    self.color_data['green']['set'] = True
                    
                if 'MIN_BLU_SIGN' in namespace:
                    self.color_data['blue']['min'] = namespace['MIN_BLU_SIGN'].tolist()
                    self.color_data['blue']['max'] = namespace['MAX_BLU_SIGN'].tolist()
                    self.color_data['blue']['set'] = True
                    
                print(f"Loaded existing parameters from {PARAM_FILE}")
            except Exception as e:
                print(f"Failed to load {PARAM_FILE}: {e}")
        else:
            print(f"No existing {PARAM_FILE} found. Using default zeros.")

    def save_params(self):
        # 기존 형식에 맞춰 python 스크립트 형태로 문자열 생성
        py_content = f"""import numpy as np

# =============  lane  =============

MIN_WHI_LINE = np.array({self.color_data['white']['min']})
MAX_WHI_LINE = np.array({self.color_data['white']['max']})

MIN_YEL_LINE = np.array({self.color_data['yellow']['min']})
MAX_YEL_LINE = np.array({self.color_data['yellow']['max']})

# =============  traffic light  =============

MIN_RED_HSV = np.array({self.color_data['red']['min']})
MAX_RED_HSV = np.array({self.color_data['red']['max']})

MIN_GRE_HSV = np.array({self.color_data['green']['min']})
MAX_GRE_HSV = np.array({self.color_data['green']['max']})

# =============  intersection sign  =============

MIN_BLU_SIGN = np.array({self.color_data['blue']['min']})
MAX_BLU_SIGN = np.array({self.color_data['blue']['max']})
"""
        with open(PARAM_FILE, 'w') as f:
            f.write(py_content)
        messagebox.showinfo("저장 완료", f"{PARAM_FILE}에 색상 데이터가 파이썬 포맷으로 덮어씌워졌습니다.")

    def reset_current(self):
        c = self.current_color.get()
        self.color_data[c] = {'min': [0,0,0], 'max': [0,0,0], 'set': False}
        self.update_info_label()

    def update_info_label(self):
        c = self.current_color.get()
        d = self.color_data[c]
        if d.get('set', False):
            txt = f"{c.upper()}\nMIN: {d['min']}\nMAX: {d['max']}"
        else:
            txt = f"{c.upper()}\n설정된 값 없음 (클릭하여 추가)"
        self.info_label.config(text=txt)


def main(args=None):
    rclpy.init(args=args)
    
    root = tk.Tk()
    ui = ColorPickerUI(root)
    node = ColorPickerNode(ui)
    
    def ros_spin_loop():
        if rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            root.after(10, ros_spin_loop)

    root.after(10, ros_spin_loop)
    
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()