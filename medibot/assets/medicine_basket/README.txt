视频原篮体重建（修正版）

以项目根目录 ti lan.mp4 的0、4.2、5.8、6.8、8.8秒原帧为外观依据，
并采用用户提供的实测外部尺寸：长19cm、宽13cm、总高16cm；
篮身高10.5cm；提手高5.5cm、外宽10cm。

本版外形
  提手沿一侧长边（Y=-60.5mm）竖起，为半椭圆形扁带，篮中央上方保持开放。
  篮口接近椭圆/跑道形；篮体明显收底，底部圆滑过渡。
  72条圆滑弯曲竖筋、薄篮沿；没有前版的横跨中央提手或厚底框。
  底孔按交错圆孔排列，中央留出无孔区；侧面有CECILY PARIS字样近似印花。
  ../../analysis/medicine_basket/reference_comparison.png：视频原帧与本模型多视角对照。
  ../../analysis/medicine_basket/reference/：所用视频原帧，保留原画面。
  未从视频准确测得的壁厚、条数、细节曲率和印花图案仍为近似。

文件
  medicine_basket.usdc：默认根 /MedicineBasket，独立动态刚体。
  medicine_basket.urdf：单物理link，白色主体STL及印花DAE使用相对路径。
  meshes/medicine_basket.stl：主体视觉网格，单位米。
  side_label.png：USD与URDF印花共享的本地纹理。
  复制整个目录即可保持模型资源独立。

交互
  碰撞按篮底、弯曲竖条、薄边框、侧提手拆分，保留篮口、条间和提手开口。
  底部小孔仅作视觉细节；碰撞篮底连续，避免药品从排水孔漏出。
  一个动态刚体、开启CCD；120g质量为假定值，不是实测。
  提手固定直立，本版没有折叠铰链。
  顶部可用包络约18.5×12.5cm、底部约14.9×8.9cm，圆角进一步限制可用空间。
  当前输液瓶长17.65cm，高于篮身，可竖放且上部露出；不能假定完全平躺在底部。
  /MedicineBasket/HandleGraspFrame=(0,-0.0605,0.1585)，为侧提手顶部中心。
  /MedicineBasket/LoadFrame=(0,0,0.003)，为篮底上表面。
  /MedicineBasket/PlacementFrame=(0,0,0)，为篮底外表面。

验证与预览（全部保存在 ../../analysis/medicine_basket/）
  preview.png、reference_view.png、top_view.png、side_view.png：修正版空篮。
  loaded.png、loading_test.mp4：当前药房真实药盒和输液瓶重力装载测试。
  validation.json：尺寸、单刚体、装载开口、侧提手开口、物品保持和源场景不变检查。
  delivery.json：本版资源、视频、源码校验值。
  未执行机器人抓篮、提起或搬运。本次没有改动楼层内的持久摆放。

在项目根目录重建
  /home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/ward/scripts/build_medicine_basket.py
  /home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/ward/scripts/validate_medicine_basket.py
  /home/fsh/miniconda3/envs/g1dwaq/bin/python medibot/ward/scripts/prepare_medicine_basket_delivery.py
