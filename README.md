# 任务广场 - 微信小程序

## 功能概述
- 发布任务：一句话需求、时间、地点、金额
- 接受任务：接单后与发布者建立会话
- 聊天对话：按任务维度的即时聊天
- 用户注册：首次登录完善昵称/手机号

## 目录结构
- `miniprogram/` 小程序前端代码
- `cloudfunctions/` 云函数

## 准备工作
1. 微信开发者工具创建云开发环境，复制 `环境ID`
2. 将 `miniprogram/app.js` 中 `YOUR_CLOUD_ENV_ID` 替换为你的环境ID
3. 将 `project.config.json` 中 `YOUR_APPID_HERE` 替换为你的AppID
4. 在云开发数据库中新建集合：
   - `users` 索引：`openid`(升序)
   - `tasks` 索引：`ownerOpenid`、`acceptorOpenid`(可选)
   - `messages` 索引：`taskId`、`createdAt`(升序)

## 云函数部署
- 在开发者工具左侧 `云开发` 面板中逐个右键 `login / createUser / publishTask / acceptTask / sendMessage` -> `上传并部署：云端安装依赖`

## 运行
- 用微信开发者工具打开本项目根目录
- 选择云开发环境后即可预览

## 注意
- 本示例为最小可用版本，未做复杂权限与风控校验，请上线前补充。

