# gv stereo depth python version # function : 1. provide gv d100 depth camera python interface 

# dependency packages
1. libusb1.0
2. libuvc
3. pip3 install pytest


# interface 
1. initDeivce: init gvD100 
2. setGvDeviceStreamStatus : set gvD100 strame status(0 (close), 1(ir), 2(depth), 3(color), 4(ir+depth), 5(color+depth))
3. setGvRgbRatio: 0: vga; 1: HD
    注意： 
        使用高分辨率图像的步骤如下：
            1. 相机初始化
            2. 设置分辨率的模式:setGvGbgRatio
            3. 相机硬重启 : hardwareResetCamera
            4. 相机重新初始化： initDeivce
            5. 设置相机数据流格式：enableCamera
            6. 开启相机数据流: setGvDeviceStreamStatus
            7. 获取数据流: getColorStreamData
4. hardwareResetCamera: handware reset camera
5. enableCamera: deviceId, enale(true , false) bandwidth, uvc_format(3: YUV, 7:MJEPG), type(0: VGA, 1: HD)
6. setGvStreamFps : set gvD100 fps
7. setGvStreamBandwidth :  set gvD100 stream bandwidth(0, 512,	1020,	1536,	2040,	2556,	3060)
8. getDeviceNum: get gvD100 camera number
9. setGvIRLightPower :  set gvD100 ir light power(0~1300)
10. getIrStreamData :  get gvD100 ir stream data 
11. getDepthStreamData :  get gvD100 depth stream data
12. getColorStreamData :  get gvD100 Color stream data
13. getAlignedDepthColorData : get gvD100 align color and depth stream data
14. getAlignedHDDepthColorData : get gvD100 align hd color and depth stream data

15. getGvCameraParams :  get gvD100 camera  params
    .1 name : gvD100 name
    .2 sn :  gvD100 sn
    .3 usbPortId :  gvD100 port id
    .4 gvD100 calib params : 
        fx 
    	fy 
    	cx 
        cy 
        baseline
        leftIRCameraMatrix 
        leftIRDistCoeff
        rightIRCameraMatrix 
        rightIRDistCoeffs 
        IR2IRRotationMatrix 
        IR2IRTranslationMatrix 
        leftRGBCameraMatrix 
        leftRGBDistCoeffs 
        rightRGBCameraMatrix 
        rightRGBDistCoeffs 
        IR2RGBRotation 
        IR2RGBTranslation 
        rightHdRGBCameraMatrix
        rightHdRGBDistCoeffs
        IR2RGBHdRotation
        IR2RGBHdTranslation

16. ISP Parms (addressIdx : 内部相机数据起始地址;  cameraIndex : 表示对哪个相机进行isp调整(0 : IR ; 2 : RGB))
    setGvExposureGain :   
        <功能>：设置相机 Exposure、Gain 参数
        <说明>：相机断电后还原默认值
        bool setGvExposureGain(int addressIdx, int cameraIndex, int autoManualExposure, float manualExposureValue, float manualGainValue); 
    getGvExposureGain :
        <功能>：获取相机当前 Exposure、Gain 参数
        bool getGvExposureGain(int addressIdx, int cameraIdx);
    setGvCrop :
        <功能>：设置相机 brightness、saturation、hue、contrast 参数
        <说明>：相机断电后还原默认值
        //cproc id : brightness(1), saturation(3),  hue(2), contrast(4)
        bool setGvCrop(int addressIdx, int cameraIdx, int cprocId, int onOff, float value);
    getGvCrop : 
        <功能>：获取相机 brightness、saturation、hue、contrast 参数
        bool getGvCrop(int addressIdx, int cameraIdx);
    setGvSPWB :
        <功能>：设置相机白平衡参数
        <说明>：相机断电后还原默认值
        bool setGvSPWB(int addressIdx, int cameraIndex, int autoManualWb, float wbR, float wbGr, float wbGb, float wbB);
    getGvSPWB :
        <功能>：获取相机白平衡参数
b       ool getGvSPWB(int addressIdx, int cameraIdx);
    setGvGamma : 
        <功能>：设置相机 Gamma 状态
        <说明>：默认 Enable，相机断电后还原默认值
        bool setGvGamma(int addressIdx, int cameraIndex, int onOff);
    getGvGamma  :
        <功能>：获取相机 Gamma 状态
        bool getGvGamma(int addressIdx, int cameraIdx);
    setGvSharpness :
        <功能>：设置相机 sharpness、noise 参数
        <说明>：相机断电后还原默认值
        bool setGvSharpness(int addressIdx, int cameraIndex, int onOff, int denoiseLevel, int sharpnessLevel);
    getGvSharpness :
        <功能>：获取相机 sharpness、noise 参数
        bool getGvSharpness(int addressIdx, int cameraIdx);
    
    使用流程： 
        step1 : 设置输出的图像数据流
        step2 : 打开相机
        step3 : 输出图像数据
        step4 : 依需求通过各接口
        step5: 进行参数设置
