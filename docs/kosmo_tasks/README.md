# kosmo BMK：任务文档

Kosmo 家电店实景扫描场景 + Unitree G1（Isaac Sim 6.2）上的 3 个任务，各 5 个布局。

| 任务 | 名称 | 指令 | 任务卡 | 图集 |
|---|---|---|---|---|
| open_microwave | K01 开微波炉 | 把微波炉的门完全打开 | [open_microwave.md](open_microwave.md) | [截图](img/open_microwave_contact.jpg) · [俯视](img/open_microwave_topdown.png) |
| move_orange_to_table | K02 把橘子拿到卡座桌 | 把水吧台上的橘子拿到桌子上 | [move_orange_to_table.md](move_orange_to_table.md)（改版说明 [K02_orange.md](K02_orange.md)） | [截图](img/move_orange_to_table_contact.jpg) · [俯视](img/move_orange_to_table_topdown.png) |
| cart_drinks_to_cart | K03 饮料放进购物车 | 推购物车到水吧台前，把葡萄汁、橙汁、可乐逐个放进购物车 | [cart_drinks_to_cart.md](cart_drinks_to_cart.md) | [截图](img/cart_drinks_to_cart_contact.jpg) · [俯视](img/cart_drinks_to_cart_topdown.png) |

- 2026-11-25 K02 从保温壶改成橘子（用户决定），旧任务 `move_thermos_to_table` 不再计入 BMK。
- 测评报告格式：[eval_report_template.md](eval_report_template.md)
- 8 个工作项的进度：[STATUS.md](STATUS.md)
- 重新出图：`make_gallery.py`（只要 pillow + matplotlib，不需要 Isaac；截图从容器 `/tmp/kosmo_out/layout_stills/` 拷出）
