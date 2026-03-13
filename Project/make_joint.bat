del %~dp0\ota\*.* /q

set /p str=<%~dp0\bootloader\version.h
echo 从第21个字符开始，截取14个字符：
set str2=%str:~20,14%
cd ..

cd %~dp0\build_config
echo #define MOTOR_TYPE JCI//>joint_claw.h
cd ..
"C:\Program Files (x86)\IAR Systems\Embedded Workbench 7.2\common\bin\"IarBuild.exe %~dp0\EWARM\Project.ewp -build buildB
xcopy %~dp0\EWARM\buildB\Exe\B.bin %~dp0\ota /y
cd %~dp0\ota
ren B.bin "joint-b-%str2%.bin"
cd ..

"C:\Program Files (x86)\IAR Systems\Embedded Workbench 7.2\common\bin\"IarBuild.exe %~dp0\EWARM\Project.ewp -build buildC
xcopy %~dp0\EWARM\buildC\Exe\C.bin %~dp0\ota /y
cd %~dp0\ota
ren C.bin "joint-c-%str2%.bin"
cd ..

"C:\Program Files (x86)\IAR Systems\Embedded Workbench 7.2\common\bin\"IarBuild.exe %~dp0\EWARM\Project.ewp -build buildA
xcopy %~dp0\EWARM\buildA\Exe\A.bin %~dp0\ota /y
cd %~dp0\ota
ren A.bin "joint-a-%str2%.bin"
cd ..

xcopy %~dp0\bootloader\package_info.json %~dp0\ota\ /y
cd %~dp0/ota

rem 定义变量延迟环境，关闭回显
@echo off&setlocal enabledelayedexpansion
rem 读取a.txt所有内容
for /f "eol=* tokens=*" %%i in (package_info.json) do (
rem 设置变量a为每行内容
set a=%%i
rem 如果该行有number，则将其改为版本号
set "a=!a:number=%str2%!"
rem 把修改后的全部行存入$
echo !a!>>$)
rem 用$的内容替换原来a.txt内容
move $ package_info.json

set tar="C:\Program Files\7-Zip\"7z.exe
%tar% a -ttar -so joint-%str2%.tar | %tar% a -si joint-%str2%.tar.gz

cd..














