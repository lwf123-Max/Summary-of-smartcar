import rospy

def detect_objects(self, target_type, max_attempts=1):
        """物体检测（连续尝试最多3次）"""
        for attempt in range(max_attempts):
            ret, frame = self.cap.read()
            if not ret:
                print("错误: 无法抓取帧。")
                continue  # 跳过本次循环继续尝试

            # 图像预处理
            img = cv2.resize(frame, (self.opt.img_size, self.opt.img_size))
            img = img[:, :, ::-1].transpose(2, 0, 1)  # BGR to RGB
            img = np.ascontiguousarray(img)
            img = torch.from_numpy(img).to(self.device)
            img = img.half() if self.half else img.float()
            img /= 255.0
            if img.ndimension() == 3:
                img = img.unsqueeze(0)

            # 推理
            pred = self.model(img, augment=self.opt.augment)[0]
            if self.half:
                pred = pred.float()

            # NMS
            pred = non_max_suppression(pred, self.opt.conf_thres, self.opt.iou_thres,
                                    multi_label=False, classes=self.opt.classes, 
                                    agnostic=self.opt.agnostic_nms)

            # 处理检测结果
            for det in pred:
                if det is not None and len(det):
                    for *xyxy, conf, cls in det:
                        x1, y1, x2, y2 = map(int, xyxy)
                        name = self.lists[int(cls)]
                        
                        # 分类逻辑
                        if name in ['苹果', '香蕉', '西瓜']:
                            current_type = '水果'
                        elif name in ['蛋糕', '可乐', '牛奶']:
                            current_type = '甜品'
                        elif name in ['土豆', '辣椒', '西红柿']:
                            current_type = '蔬菜'
                        else:
                            current_type = '其他'

                        # 绘制检测框（仅当匹配目标类型时）
                        if current_type == target_type:
                            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                            cv2.putText(frame, f"{name} ({current_type})", 
                                    (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 
                                    0.5, (0, 255, 0), 2)
                            
                            # 计算角度
                            K, dist_coeffs = self.load_camera_parameters()
                            x_center = (x1 + x2) / 2 * (800/608)
                            y_center = (y1 + y2) / 2 * (600/608)
                            theta_x, theta_y = self.pixel_to_angle(x_center, y_center, K, dist_coeffs)
                            ros_image = self.frame_to_rosimage(frame, frame_id="camera_bgr")
                            self.pub.publish(ros_image)
                            # 保存检测结果
                            save_path = f"/home/ucar/poto_yolo/detected_{name}_attempt{attempt+1}.jpg"
                            cv2.imwrite(save_path, frame)
                            
                            print(f"第 {attempt+1} 次检测成功: {name} | 角度: X={theta_x:.2f}°, Y={theta_y:.2f}°")
                            return RecognizeResponse(
                                name=name, 
                                d_x=theta_x * 3.1415926/180,  # 转为弧度
                                d_y=theta_y * 3.1415926/180
                            )

            print(f"第 {attempt+1} 次未检测到目标类型: {target_type}")
        
        return RecognizeResponse(name="未检测到物体", d_x=0.0, d_y=0.0)