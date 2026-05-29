import cv2, numpy as np

fs_i = cv2.FileStorage("/home/elf/binocular_camera_solution/save_img/intrinsics.yml", cv2.FILE_STORAGE_READ)
M1=fs_i.getNode("M1").mat(); D1=fs_i.getNode("D1").mat()
M2=fs_i.getNode("M2").mat(); D2=fs_i.getNode("D2").mat(); fs_i.release()
fs_e = cv2.FileStorage("/home/elf/binocular_camera_solution/save_img/extrinsics.yml", cv2.FILE_STORAGE_READ)
R=fs_e.getNode("R").mat(); T=fs_e.getNode("T").mat(); fs_e.release()

# 用标定图像而不是实时帧——排除采集差异
results = []
for i in range(5):
    img_l = cv2.imread(f"/home/elf/binocular_camera_solution/save_img/left_{i}.jpg")
    img_r = cv2.imread(f"/home/elf/binocular_camera_solution/save_img/right_{i}.jpg")
    h,w = img_l.shape[:2]

    R1,R2,P1,P2,Q,_,_=cv2.stereoRectify(M1,D1,M2,D2,(w,h),R,T,
        flags=cv2.CALIB_ZERO_DISPARITY,alpha=0)
    mx1,my1=cv2.initUndistortRectifyMap(M1,D1,R1,P1,(w,h),cv2.CV_32FC1)
    mx2,my2=cv2.initUndistortRectifyMap(M2,D2,R2,P2,(w,h),cv2.CV_32FC1)
    rl=cv2.remap(img_l,mx1,my1,cv2.INTER_LINEAR)
    rr=cv2.remap(img_r,mx2,my2,cv2.INTER_LINEAR)
    gl=cv2.cvtColor(rl,cv2.COLOR_BGR2GRAY)
    gr=cv2.cvtColor(rr,cv2.COLOR_BGR2GRAY)

    # 用棋盘角点——这是精确的已知对应点，不存在误匹配
    ret_l,corners_l=cv2.findChessboardCorners(gl,(8,5))
    ret_r,corners_r=cv2.findChessboardCorners(gr,(8,5))

    if ret_l and ret_r:
        corners_l=cv2.cornerSubPix(gl,corners_l,(5,5),(-1,-1),
            (cv2.TERM_CRITERIA_EPS+cv2.TERM_CRITERIA_MAX_ITER,30,0.001))
        corners_r=cv2.cornerSubPix(gr,corners_r,(5,5),(-1,-1),
            (cv2.TERM_CRITERIA_EPS+cv2.TERM_CRITERIA_MAX_ITER,30,0.001))

        dy_list=[]
        for cl,cr in zip(corners_l,corners_r):
            dy=abs(float(cl[0][1])-float(cr[0][1]))
            dy_list.append(dy)

        avg_dy=np.mean(dy_list)
        max_dy=np.max(dy_list)
        results.append((i,avg_dy,max_dy,len(dy_list)))
        print(f"图像{i:02d}: Avg dy={avg_dy:.3f}px  Max dy={max_dy:.3f}px  角点数={len(dy_list)}")
    else:
        print(f"图像{i:02d}: 未检测到棋盘格")

if results:
    all_avg = np.mean([r[1] for r in results])
    all_max = np.max([r[2] for r in results])
    print(f"\n综合 Avg dy={all_avg:.3f}px  Max dy={all_max:.3f}px")
    print(f"判断: {'✅ 标定正常' if all_avg<1.0 else '⚠️ 轻微误差' if all_avg<3.0 else '❌ 标定有问题，需要重标定'}")
