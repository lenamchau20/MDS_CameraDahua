# -- coding: utf-8 --
import sys
import os
import threading
import numpy as np
import cv2
from ctypes import *

# Tự động tìm đường dẫn SDK
# current_dir = os.path.dirname(os.path.abspath(__file__))
# sys.path.append(os.path.join(current_dir, "MVSDK"))
# from IMVApi import *
from MVSDK.IMVApi import *
class DahuaCamera:
    def __init__(self, index=0):
        self.cam = MvCamera()
        self.handle = None
        self.is_grab = False
        self.frame_data = None
        self.index = index
        self.lock = threading.Lock()

    def open(self):
        # Detect camera
        deviceList = IMV_DeviceList()
        nRet = MvCamera.IMV_EnumDevices(deviceList, IMV_EInterfaceType.interfaceTypeAll)
        if nRet != IMV_OK or deviceList.nDevNum == 0:
            print("Không tìm thấy camera!")
            return False

        # Tạo handle và mở camera
        self.cam.IMV_CreateHandle(IMV_ECreateHandleMode.modeByIndex, byref(c_void_p(self.index)))
        nRet = self.cam.IMV_Open()
        if nRet != IMV_OK:
            print(f"Lỗi mở camera: {nRet}")
            return False

        # Cấu hình mặc định: Tắt trigger để chạy liên tục
        self.cam.IMV_SetEnumFeatureSymbol("TriggerMode", "Off")
        self.cam.IMV_StartGrabbing() # Camera bắt đầu gửi frame
        
        # Chạy thread đọc ảnh
        self.is_grab = True
        self.thread = threading.Thread(target=self._update_frame)
        self.thread.daemon = True # Tự tắt khi chương trình chính tắt
        self.thread.start()
        return True

    def _update_frame(self):
        """Luồng chạy ngầm để lấy ảnh liên tục"""
        while self.is_grab: #Mỗi vòng lấy 1 frame từ camera
            frame = IMV_Frame() 
            stPixelConvertParam = IMV_PixelConvertParam()
            
            nRet = self.cam.IMV_GetFrame(frame, 1000)
            if nRet == IMV_OK:
                # Camera raw data convert sang BGR (OpenCV dùng)
                nDstBufSize = frame.frameInfo.width * frame.frameInfo.height * 3
                pDstBuf = (c_ubyte * nDstBufSize)()
                
                stPixelConvertParam.nWidth = frame.frameInfo.width
                stPixelConvertParam.nHeight = frame.frameInfo.height
                stPixelConvertParam.ePixelFormat = frame.frameInfo.pixelFormat
                stPixelConvertParam.pSrcData = frame.pData
                stPixelConvertParam.nSrcDataLen = frame.frameInfo.size
                stPixelConvertParam.eDstPixelFormat = IMV_EPixelType.gvspPixelBGR8
                stPixelConvertParam.pDstBuf = pDstBuf
                stPixelConvertParam.nDstBufSize = nDstBufSize
                
                if self.cam.IMV_PixelConvert(stPixelConvertParam) == IMV_OK:
                    # Chuyển sang NumPy array an toàn với Lock
                    rgbBuff = c_buffer(b'\0', stPixelConvertParam.nDstBufSize)
                    memmove(rgbBuff, stPixelConvertParam.pDstBuf, stPixelConvertParam.nDstBufSize)
                    with self.lock: #Lock (tránh crash): thread camera đang ghi, main loop đang đọc
                        self.frame_data = np.frombuffer(bytearray(rgbBuff), dtype=np.uint8).reshape(
                            stPixelConvertParam.nHeight, stPixelConvertParam.nWidth, 3
                        ) #ảnh dạng numpy (OpenCV)
                
                self.cam.IMV_ReleaseFrame(frame)
                del pDstBuf

    def read(self):
        """Hàm lấy khung hình mới nhất"""
        with self.lock: 
            return self.frame_data if self.frame_data is not None else None

    def close(self):
        self.is_grab = False
        if hasattr(self, 'thread'):
            self.thread.join()
        self.cam.IMV_StopGrabbing()
        self.cam.IMV_Close()
        self.cam.IMV_DestroyHandle()
        print("Camera đã đóng.")