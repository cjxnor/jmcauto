# GIT操作步骤

1. 配置git
```shell
#尖括号及里面的内容按需替换
#没有配置过姓名邮箱的需先配置
git config --global user.name "<名字>"
git config --global user.email "<邮箱>"
#配置上传时只匹配当前分支
git config --global push.default simple
```
2. 克隆git仓库，并创建自己的分支
```shell
#clone需输入caros账号的密码
git clone ssh://caros@10.89.114.243//mnt/jmcauto.git
cd jmcauto #一定要进入该git文件夹
git checkout <模块名> #带-b参数时为新建分支
```
3. 拷贝代码到git文件夹下时，一般拷到modules文件夹下，不要删除原文件，而是合并或修改
4. 提交修改
```shell
git pull #拉取远程服务器上的更新，有冲突的文件部分需要手动合并
#若有新增文件，则需输入git add，若只是修改文件，可以直接git commit -a
git add <代码文件夹> <或者文件> ... #多个文件夹或文件之间以空格分开,全部添加直接输入git add .
git commit -a #添加注释和版本号
```
5. 上传代码到远程服务器
```shell
git push --set-upstream origin <分支名> #请勿push master分支
#执行一次上方指令后,以后再上传代码不需要输入--set-upstream
#远程拉取下来的分支可直接git push
```

# 工控机及环境配置步骤见[漫游指南](./漫游指南.md)
###test
