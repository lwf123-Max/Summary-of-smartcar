cd /home/duzhong/dzacs/src/rknn_pt_light/pictures
read -p "请输入你要保存的压缩包的名字:" user_input
tar -cvf $user_input.tar *.jpg
echo "保存完成"
rm *.jpg