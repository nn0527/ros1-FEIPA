# 异步日志队列模块：提供本文件中的适配方法。
import logging
import queue
import threading
import time


# 异步日志队列：把慢速写日志移到后台
class AsyncLogDispatcher:
    # 队列设置：准备容量、计数和工作线程
    def __init__(self, capacity=256):
        if not isinstance(capacity, int) or capacity < 1:
            raise ValueError("async log capacity must be a positive integer")
        self.queue = queue.Queue(maxsize=capacity)
        self.closed = threading.Event()
        self.stats_lock = threading.Lock()
        self.enqueued = self.dropped = self.delivered = self.handler_errors = 0
        self.max_handler_s = 0.0
        self.reported_dropped = 0
        self.worker = threading.Thread(target=self._run, name="ros-log-writer", daemon=True)
        self.worker.start()

    # 提交日志：把新记录放入队列
    def submit(self, record, sinks):
        if self.closed.is_set():
            return
        try:
            self.queue.put_nowait((record, sinks))
        except queue.Full:
            with self.stats_lock:
                self.dropped += 1
        else:
            with self.stats_lock:
                self.enqueued += 1

    # 队列状态：读取待写和丢弃等计数
    def snapshot(self):
        with self.stats_lock:
            return dict(enqueued=self.enqueued, dropped=self.dropped,
                        delivered=self.delivered, handler_errors=self.handler_errors,
                        max_handler_s=self.max_handler_s, queued=self.queue.qsize(),
                        capacity=self.queue.maxsize)

    # 关闭队列：通知后台结束并等待收尾
    def close(self):
        self.closed.set()

    # 写入日志：将一条记录交给日志处理器
    def _deliver(self, record, sinks):
        started = time.monotonic()
        for sink in sinks:
            if record.levelno < sink.level:
                continue
            try:
                sink.handle(record)
            except Exception:
                with self.stats_lock:
                    self.handler_errors += 1
        with self.stats_lock:
            self.max_handler_s = max(self.max_handler_s, time.monotonic() - started)

    # 后台循环：逐条处理等待写入的记录
    def _run(self):
        while not self.closed.is_set() or not self.queue.empty():
            try:
                record, sinks = self.queue.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                self._deliver(record, sinks)
                with self.stats_lock:
                    self.delivered += 1
                    dropped = self.dropped
                if dropped > self.reported_dropped:
                    summary = logging.LogRecord(
                        "rosout", logging.WARNING, __file__, 0,
                        "Async log queue overflow: dropped %d records; control callbacks did not wait",
                        (dropped - self.reported_dropped,), None)
                    self.reported_dropped = dropped
                    self._deliver(summary, sinks)
            finally:
                self.queue.task_done()


# 日志处理器：把标准日志接入后台队列
class NonBlockingLogHandler(logging.Handler):
    # 处理器设置：保存分发器和实际输出处理器
    def __init__(self, dispatcher, sinks):
        super().__init__(level=logging.NOTSET)
        self.dispatcher, self.sinks = dispatcher, tuple(sinks)

    # 收到日志：把记录交给后台分发
    def emit(self, record):
        self.dispatcher.submit(record, self.sinks)


_installed = None


# 异步日志安装：替换当前日志的同步写入方式
def install_async_logging(capacity=256):
    global _installed
    if _installed is not None:
        return _installed
    root, rosout = logging.getLogger(), logging.getLogger("rosout")
    root_sinks = tuple(root.handlers)
    rosout_sinks = list(rosout.handlers)
    if rosout.propagate:
        parent = rosout.parent
        while parent is not None:
            rosout_sinks.extend(parent.handlers)
            if not parent.propagate:
                break
            parent = parent.parent
    dispatcher = AsyncLogDispatcher(capacity)
    root.handlers = [NonBlockingLogHandler(dispatcher, root_sinks)]
    rosout.handlers = [NonBlockingLogHandler(dispatcher, rosout_sinks)]
    rosout.propagate = False
    _installed = dispatcher
    return dispatcher


# ROS 日志安装：为 ROS 日志启用后台写入
def install_ros_async_logging(rospy):
    dispatcher = install_async_logging(int(rospy.get_param("~async_log_capacity", 256)))
    rospy.on_shutdown(dispatcher.close)
    rospy.set_param("~async_logging_enabled", True)
    return dispatcher
