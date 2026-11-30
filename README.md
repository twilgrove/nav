# nav

导航源码仓库。CI 在 [nav_docker](https://github.com/twilgrove/nav_docker) 的 dev 镜像里编译，打包成 deb：

| 包 | 容器镜像 | 产出 |
|---|---|---|
| `nav-dev` | dev（带编译工具，含源码） | 每次 push：Actions 产物；打 tag：Release |
| `nav` | runtime | 打 tag `v*`：Release |

两个包互斥，装一个会替换另一个。

## 安装 / 升级

```bash
sudo apt install ./nav-dev_<版本>_arm64.deb
```

装完自动启动；镜像不在本地时自动拉取（默认走 `ghcr.nju.edu.cn` 加速）。升级同样直接装新包。

## 目录

```
/opt/nav/
├── install/   编译产物
├── src/       源码（仅 nav-dev）
├── config/    nav.env（自己的配置，升级保留）、nav.env.default、image.env
├── scripts/   服务脚本
├── systemd/   服务文件
├── maps/      <地图名>/points.pcd（3D 全高度）、map2d.pgm + map2d.yaml（2D，按高度截取，黑白，map_server 格式）
└── log/       launch 日志：<日期>/<时间>/<节点>.log
```

## 探索模式

`bringup.launch.py` 启动：MID-360S 驱动 → rko_lio（里程计，odom→livox_frame）→ lio_pgo（关键帧位姿图 + 近距离回环，只维护 map→odom）→ voxel_mapper（增量 3D 地图）→ nav2（全局/局部代价地图直接吃雷达点云，TEB 跟踪）。

| launch 参数 | 默认 | 作用 |
|---|---|---|
| `driver` | `true` | 启动雷达驱动（IP 在 `nav_bringup/config/MID360s_config.json`） |
| `pgo` | `true` | 位姿图回环；`false` 时 map 与 odom 重合 |
| `nav` | `true` | 启动 nav2 |
| `use_sim_time` | `false` | 回放 bag 时设 `true` |

参数：`nav_bringup/config/explore.yaml`（lio_pgo、voxel_mapper）、`nav_bringup/config/nav2.yaml`（nav2）、`rko_lio/config/rko_lio_mid360s.yaml`（rko_lio）。地图退出时自动保存，也可以手动：

```bash
ros2 service call /voxel_mapper/save std_srvs/srv/Trigger
```

## 配置

`/opt/nav/config/nav.env`，改完 `sudo systemctl restart nav-container` 生效：

| 变量 | 默认 | 作用 |
|---|---|---|
| `ROS_DOMAIN_ID` | `0` | |
| `RMW_IMPLEMENTATION` | `rmw_fastrtps_cpp` | |
| `ROS_LOCALHOST_ONLY` | `0` | |
| `NAV_LAUNCH` | `nav_bringup bringup.launch.py` | 总 launch（`ros2 launch` 的参数） |
| `NAV_HOME` | uid 1000 的主目录 | 挂到容器 `/data` |
| `NAV_REGISTRY_MIRROR` | `ghcr.nju.edu.cn` | 拉镜像的加速站，留空直连 |
| `NAV_DOCKER_ARGS` | 空 | 额外的 `docker run` 参数 |
| `NAV_LOG_KEEP_DAYS` | `30` | launch 日志保留天数，`0` 不清理 |

## 常用

```bash
sudo systemctl restart nav-container    # 重建容器（改了 nav.env 后执行）
sudo systemctl restart nav-launch       # 只重启 launch
journalctl -u nav-launch -f             # 看 launch 输出
docker exec -it nav bash                # 进容器，宿主机主目录在 /data
colcon build                            # 容器内手动编译（nav-dev），产物覆盖 /opt/nav/install
```

## 卸载

```bash
sudo apt purge nav-dev nav                                        # 删除服务、容器和整个 /opt/nav（含地图）
docker images -q ghcr.io/twilgrove/nav_docker | xargs -r docker rmi  # 删除镜像
```

只 `remove` 不 `purge` 会保留 `/opt/nav` 下的日志、配置和地图。
