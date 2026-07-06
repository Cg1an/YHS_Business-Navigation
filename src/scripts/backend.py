import asyncio
import websockets
import os
import json

# 保存文件的目录
SAVE_DIR = "received_files"

# 确保保存目录存在
if not os.path.exists(SAVE_DIR):
    os.makedirs(SAVE_DIR)

async def handle_connection(websocket, path):
    """
    处理 WebSocket 连接
    """
    print("Client connected")

    try:
        while True:  # 保持连接，允许多次发送
            # 接收客户端发送的文件内容和目标路径
            message = await websocket.recv()
            data = json.loads(message)  # 解析 JSON 数据
            file_content = data["fileContent"]  # 获取文件内容
            target_path = data["targetPath"]  # 获取目标路径（包含目录和文件名）

            # 生成文件名
            file_name = "received_file_{}.yaml".format(len(os.listdir(SAVE_DIR)) + 1)
            file_path = os.path.join(SAVE_DIR, file_name)

            # 将文件内容保存到本地
            with open(file_path, "w") as file:
                file.write(file_content)
            print("File saved to {}".format(file_path))

            # 覆盖目标路径中的文件
            try:
                with open(target_path, "w") as target_file:
                    target_file.write(file_content)
                print("File copied to {}".format(target_path))
                # 发送成功消息给客户端
                await websocket.send("File received, saved, and copied successfully!")
            except Exception as e:
                # 如果目标路径无法写入，发送错误消息
                error_message = f"Failed to copy file to {target_path}: {str(e)}"
                print(error_message)
                await websocket.send(error_message)

    except websockets.exceptions.ConnectionClosed:
        print("Client disconnected")
    except Exception as e:
        print("Error: {}".format(e))
        await websocket.send("Error: {}".format(e))

# 启动 WebSocket 服务器
start_server = websockets.serve(handle_connection, "192.168.1.102", 9000)  # 默认端口改为 9000

print("WebSocket server started on ws://192.168.1.102:9000")

# 运行事件循环
try:
    asyncio.get_event_loop().run_until_complete(start_server)
    asyncio.get_event_loop().run_forever()
except KeyboardInterrupt:
    print("Server stopped by user")
except Exception as e:
    print("Server error: {}".format(e))
finally:
    asyncio.get_event_loop().close()
