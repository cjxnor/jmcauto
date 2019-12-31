# GIT操作步骤

```shell
#尖括号及里面的内容按需替换
#没有配置过姓名邮箱的需先配置
git config --global user.name "<名字>"
git config --global user.email "<邮箱>"
#clone需输入caros账号的密码
git clone ssh://caros@10.89.114.243//mnt/jmcauto.git
cd jmcauto
git checkout -b <模块名>
#拷贝代码到本地的git文件夹下
git add <代码文件夹> <文件> ... #多个文件夹或文件之间以空格分开
git commit #添加注释和版本号
git push origin <分支名> #请勿push master分支
```

# 工控机及环境配置步骤见[Apollo漫游指南](./Apollo漫游指南.md)
