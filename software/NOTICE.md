# 软件许可证与依赖

- 本项目有权授权的软件源码以 GNU General Public License 第 3 版或任何后续版本发布（`GPL-3.0-or-later`）。[许可证全文](LICENSE)
- 逐飞科技 TC264 开源库（随工程的版本标记为 V3.4.1）及其衍生文件保留原有版权和许可声明。`user/` 包含本项目修改过的逐飞工程模板。[逐飞许可声明](libraries/doc/GPL3_permission_statement.txt) · [上游项目](https://gitee.com/seekfree/TC264_Library)
- `libraries/infineon_libraries/` 收录英飞凌 iLLD 及相关底层文件。版权和许可条款见相应文件头。

`libraries/zf_device/zf_device_config.a` 是原工程链接的逐飞预编译静态库。仓库提供其接口头文件，编译前请下载[上游存档中的静态库](https://gitee.com/seekfree/TC264_Library/raw/0853c2d60762aa149b3fe129b6e6dab81ddb6bd4/Seekfree_TC264_Opensource_Library/libraries/zf_device/zf_device_config.a)并放回上述路径。上游下载文件与原工程文件的 SHA-256 一致，均为 `c0251651caf2526c01f17638b3ade4ebb79f1a62da9b8dc1e2a4b0387c8d307c`。
