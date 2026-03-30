## 使用evo直接对齐

```shell
(evo_env) humble@WIN-ILTNCBRF4S3:~/code/Odometry/localMap2MGRS-ws/data$ evo_traj tum --ref gnss_pose_tum.txt lidar.txt -p -a -v
   Loaded 6372 stamps and poses from: lidar.txt
   Loaded 28145 stamps and poses from: gnss_pose_tum.txt
   Found 5629 of max. 6372 possible matching timestamps between...
           reference
   and:    lidar.txt
   ..with max. time diff.: 0.01 (s) and time offset: 0.0 (s).
   Aligning lidar.txt to reference.
   Aligning using Umeyama's method...
   Rotation of alignment:
   [[-0.78364816 -0.61935597  0.04789308]
    [ 0.61924764 -0.78496927 -0.01885743]
    [ 0.04927406  0.01488009  0.99867445]]
   Translation of alignment:
   [2.49655741e+04 8.91583034e+04 1.12521345e+01]
   Scale correction: 1.0
   name:   lidar
   infos:
           duration (s)    635.2999058
           nr. of poses    5629
           path length (m) 1000.2936474330374
           pos_end (m)     [2.49673481e+04 8.91489438e+04 1.15076705e+01]
           pos_start (m)   [2.49656383e+04 8.91582532e+04 1.13118550e+01]
           t_end (s)       635.2999058
           t_start (s)     0.0

name:   gnss_pose_tum
infos:
        duration (s)    635.319999933
        nr. of poses    28145
        path length (m) 990.6453739749395
        pos_end (m)     [2.49670000e+04 8.91498207e+04 1.16488333e+01]
        pos_start (m)   [2.49660925e+04 8.91580867e+04 1.13830000e+01]
        t_end (s)       635.319999933
        t_start (s)     0.0
```



--------------------------------------------------------------------------------

## 用法

1. ```yaml
   mkdir build data
   
   cd build
   
   cmake ..
   
   make
   ```

   

2. 只做点云变换，不做验证

   ```yaml
   ./local_map_transform ../data/map.pcd mgrs_map.pcd 0.2 0
   ```

   

2. 开启验证功能

   ```yaml
   ./local_map_transform ../data/map.pcd mgrs_map.pcd 0.2 1 ../data/gnss_pose_tum.txt gnss_map.pcd
   
   ./local_map_transform \
     ../data/map.pcd \
     mgrs_map.pcd \
     0.2 \
     1 \
     ../data/gnss_pose_tum.txt \
     gnss_map.pcd
   ```