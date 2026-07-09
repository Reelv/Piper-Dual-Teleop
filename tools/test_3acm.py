import pyrealsense2 as rs
import numpy as np
import cv2
import time


def _start_pipeline_with_fallback(pipeline: rs.pipeline, serial_number: str = None):
    """Start the pipeline using a color format supported by the connected device."""
    width, height, fps = 640, 480, 30
    supported_color_formats = [
        rs.format.bgr8,
        rs.format.rgb8,
        rs.format.yuyv,
    ]

    for color_format in supported_color_formats:
        config = rs.config()
        if serial_number:
            config.enable_device(serial_number)
        config.enable_stream(rs.stream.color, width, height, color_format, fps)

        try:
            config.resolve(rs.pipeline_wrapper(pipeline))
            profile = pipeline.start(config)
            return profile, color_format
        except RuntimeError:
            continue

    raise RuntimeError(
        f"相机 {serial_number or 'unknown'} 不支持 640x480@30 的彩色流"
    )


def _get_camera_serial_numbers(devices):
    """获取所有相机的序列号"""
    serial_numbers = []
    for device in devices:
        serial = device.get_info(rs.camera_info.serial_number)
        serial_numbers.append(serial)
        print(f"检测到相机序列号: {serial_numbers}")
    return serial_numbers


def _convert_color_frame_to_bgr(color_frame):
    """转换彩色帧到BGR格式"""
    color_image = np.asanyarray(color_frame.get_data())
    frame_format = color_frame.profile.format()

    if frame_format == rs.format.bgr8:
        return color_image
    if frame_format == rs.format.rgb8:
        return cv2.cvtColor(color_image, cv2.COLOR_RGB2BGR)
    if frame_format == rs.format.yuyv:
        return cv2.cvtColor(color_image, cv2.COLOR_YUV2BGR_YUY2)

    if len(color_image.shape) == 2:
        return cv2.cvtColor(color_image, cv2.COLOR_GRAY2BGR)
    return color_image


class CameraDevice:
    """管理单个相机"""
    def __init__(self, serial_number, camera_id):
        self.serial_number = serial_number
        self.camera_id = camera_id
        self.pipeline = rs.pipeline()
        self.started = False
        self.color_image = None
        
    def start(self):
        """启动相机"""
        _start_pipeline_with_fallback(self.pipeline, self.serial_number)
        self.started = True
        
    def stop(self):
        """停止相机"""
        if self.started:
            try:
                self.pipeline.stop()
            except:
                pass
            self.started = False
            
    def get_frame(self):
        """获取一帧彩色图像"""
        if not self.started:
            return False
            
        try:
            frames = self.pipeline.wait_for_frames(5000)
            color_frame = frames.get_color_frame()
            
            if not color_frame:
                return False
            
            self.color_image = _convert_color_frame_to_bgr(color_frame)
            return True
            
        except RuntimeError as e:
            print(f"相机 {self.camera_id} 获取帧失败: {e}")
            return False
    
    def get_display_image(self):
        """获取带有标注的显示图像"""
        if self.color_image is None:
            return None
            
        display_image = self.color_image.copy()
        
        # 添加相机标识
        cv2.putText(display_image, f"Camera {self.camera_id}", 
                   (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.putText(display_image, f"SN: {self.serial_number[-8:]}", 
                   (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        
        return display_image


if __name__ == "__main__":
    # 检测相机
    print("检测相机中...")
    ctx = rs.context()
    devices = ctx.query_devices()
    
    if len(devices) == 0:
        print("未检测到 RealSense 相机！")
        exit(1)
    
    serial_numbers = _get_camera_serial_numbers(devices)
    print(f"检测到 {len(serial_numbers)} 个相机")
    
    # 创建相机设备（最多3个）
    cameras = []
    for i, serial in enumerate(serial_numbers[:3]):
        camera = CameraDevice(serial, i+1)
        cameras.append(camera)
    
    # 启动所有相机
    print("启动相机中...")
    for camera in cameras:
        try:
            camera.start()
            print(f"相机 {camera.camera_id} 启动成功")
        except Exception as e:
            print(f"相机 {camera.camera_id} 启动失败: {e}")
    
    # 创建显示窗口
    window_name = "RealSense 三视角彩色图"
    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window_name, 1920, 540)  # 3个640x480横向排列
    
    try:
        while True:
            display_images = []
            
            # 从每个相机获取帧
            for camera in cameras:
                if camera.get_frame():
                    display_image = camera.get_display_image()
                    if display_image is not None:
                        display_images.append(display_image)
            
            # 横向拼接三个相机的画面
            if len(display_images) >= 1:
                if len(display_images) == 1:
                    combined = display_images[0]
                elif len(display_images) == 2:
                    combined = np.hstack((display_images[0], display_images[1]))
                else:
                    combined = np.hstack((display_images[0], display_images[1], display_images[2]))
                
                cv2.imshow(window_name, combined)
            
            # 键盘控制
            key = cv2.waitKey(1)
            
            if key == ord('q'):  # 退出
                break
            elif key == ord('s'):  # 保存截图
                timestamp = time.time()
                for i, camera in enumerate(cameras):
                    if camera.color_image is not None:
                        cv2.imwrite(f"camera{i+1}_{timestamp}.jpg", camera.color_image)
                print(f"已保存 {len(cameras)} 个相机的图像")
    
    finally:
        # 关闭所有相机
        print("关闭相机中...")
        for camera in cameras:
            camera.stop()
        cv2.destroyAllWindows()
        print("已退出")