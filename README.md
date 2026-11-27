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
└── log/       launch 日志：<日期>/<时间>/<节点>.log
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
sudo apt purge nav-dev nav                                        # 删除服务、容器和整个 /opt/nav
docker images -q ghcr.io/twilgrove/nav_docker | xargs -r docker rmi  # 删除镜像
```

只 `remove` 不 `purge` 会保留 `/opt/nav` 下的日志和配置。
