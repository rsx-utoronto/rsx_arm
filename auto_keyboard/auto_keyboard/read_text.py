#!/usr/bin/env python3

import time

import cv2
import numpy as np
import pytesseract
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


def read_text(frame, min_conf=85, min_contrast=40):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.resize(gray, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)  
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (45, 45))

    best = None
    for op in (cv2.MORPH_TOPHAT, cv2.MORPH_BLACKHAT):
        strokes = cv2.morphologyEx(gray, op, kernel)
        level, mask = cv2.threshold(strokes, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        if level < min_contrast:   
            continue
        img = cv2.bitwise_not(mask) 
        data = pytesseract.image_to_data(img, config='--psm 11',  
                                         output_type=pytesseract.Output.DICT)
        max_len = 0
        for i, word in enumerate(data['text']):
            conf = float(data['conf'][i])
            if word.strip() and len(word.strip()) > max(2, max_len) and conf >= min_conf:
                max_len = len(word.strip()) 
                box = tuple(data[k][i] // 2 for k in ('left', 'top', 'width', 'height'))  
                best = (word.strip(), conf, box)

    def overlaps(a, b):
        ax, ay, aw, ah = a
        bx, by, bw_, bh = b
        ix = max(0, min(ax + aw, bx + bw_) - max(ax, bx))
        iy = max(0, min(ay + ah, by + bh) - max(ay, by))
        return ix * iy > 0.5 * min(aw * ah, bw_ * bh)
    kept = []
    '''for w in sorted(words, key=lambda w: -w[1]):
        if not any(overlaps(w[2], k[2]) for k in kept):
            kept.append(w)'''

    return [best] if best else [] #sorted(kept, key=lambda w: (w[2][1] // 20, w[2][0]))


class ScreenReader(Node):

    def __init__(self):
        super().__init__('screen_reader')
        self.bridge = CvBridge()
        self.period = 0.5    
        self.last_run = 0.0
        self.words = []
        self.text = ''
        self.text_pub = self.create_publisher(String, 'screen_text', 10)
        self.create_subscription(
            Image, '/camera/camera/color/image_raw', self.on_image, 10)
        self.get_logger().info('Screen reader ready.')

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        if time.time() - self.last_run > self.period:
            self.last_run = time.time()
            self.words = read_text(frame)
            text = ' '.join(w[0] for w in self.words) or 'NONE'
            #text = ' '.join(w[0] for w in self.words)
            if text != self.text:
                self.get_logger().info(f'Screen text: "{text}"')
                self.text = text
            self.text_pub.publish(String(data=text))

        for word, conf, (x, y, w, h) in self.words:
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(frame, f'{word} {conf:.0f}%', (x, max(12, y - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)
        h = frame.shape[0]
        cv2.rectangle(frame, (0, h - 28), (frame.shape[1], h), (30, 30, 30), -1)
        cv2.putText(frame, f'Text: {self.text}', (8, h - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 1, cv2.LINE_AA)

        cv2.imshow('Screen Reader', frame)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = ScreenReader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()