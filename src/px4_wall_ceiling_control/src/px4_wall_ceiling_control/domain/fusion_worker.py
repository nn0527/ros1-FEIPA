# 操作取消异常：表示排队的飞控参数操作已取消
import copy
import queue
import threading
import time


# 操作取消异常：表示排队的飞控参数操作已取消
class OperationCancelled(RuntimeError):
    '操作取消异常：表示排队的飞控参数操作已取消'


# 内存恢复记录：保存运行期间待恢复的融合参数信息
class MemoryRestoreJournal:
    # 内存记录设置：初始化空记录
    def __init__(self):
        self.data = None

    # 读取内存记录：返回当前待恢复的数据
    def load(self):
        return copy.deepcopy(self.data)

    # 保存内存记录：记下新的恢复数据
    def save(self, data):
        self.data = copy.deepcopy(data)

    # 清空内存记录：移除已不需要的恢复信息
    def clear(self):
        self.data = None


# 分阶段恢复记录：按操作阶段保存恢复状态
class StagedRestoreJournal:
    # 阶段记录设置：准备分阶段保存使用的记录对象
    def __init__(self, durable):
        self.data = durable.load()

    # 读取阶段记录：取得最新保存的数据
    def load(self):
        return copy.deepcopy(self.data)

    # 保存阶段记录：更新当前操作相关的恢复信息
    def save(self, data):
        self.data = copy.deepcopy(data)

    # 清除阶段记录：清理待恢复信息
    def clear(self):
        self.data = None


# 参数工作线程：把参数操作排队并逐个执行
class SerialParameterWorker:
    # 工作线程设置：初始化队列、执行回调和线程状态
    def __init__(self, execute, ros_clock, monotonic_clock=time.monotonic,
                 journal=None, authorize=None):
        self.execute, self.ros_clock, self.monotonic_clock = execute, ros_clock, monotonic_clock
        self.journal, self.authorize = journal, authorize
        self.requests, self.results, self.progress, self.diagnostics = (queue.Queue(maxsize=1),
            queue.Queue(), queue.Queue(), queue.Queue())
        self.thread = threading.Thread(target=self._run, name='wall-fusion-parameters', daemon=True)
        self.thread.start()

    # 提交参数操作：把新的读写任务放入队列
    def submit(self, operation, record=None, originals=None):
        self.requests.put_nowait((operation, copy.deepcopy(record), copy.deepcopy(originals)))

    # 记录操作阶段：转交当前执行进度
    def _stage(self, operation, stage):
        self.progress.put((operation, stage, self.ros_clock(), self.monotonic_clock()))

    # 后台循环：取出任务执行并反馈结果
    def _run(self):
        while True:
            task = self.requests.get()
            if task is None:
                return
            operation, record, originals = task
            timing = {'token': operation.token, 'kind': operation.kind,
                      'parameter': operation.parameter, 'value': operation.value,
                      'revision': operation.revision, 'queued_mono': operation.issued_mono,
                      'queue_s': max(0., self.monotonic_clock()-operation.issued_mono)}
            try:
                if self.authorize is not None and not self.authorize(operation):
                    raise OperationCancelled('operation superseded before dispatch')
                if operation.kind == 'set' and self.journal is not None:
                    pending = (record or {}).get('pending') or {}
                    if (pending.get('token') != operation.token
                            or pending.get('parameter') != operation.parameter
                            or pending.get('value') != operation.value
                            or set((record or {}).get('originals', {})) != {'EKF2_OF_CTRL', 'EKF2_RNG_CTRL'}):
                        raise ValueError('missing matching durable write intent')
                    self._stage(operation, 'persisting')
                    began = self.monotonic_clock()
                    self.journal.save(record)
                    timing['persist_s'] = self.monotonic_clock()-began
                if self.authorize is not None and not self.authorize(operation):
                    raise OperationCancelled('operation superseded before dispatch')
                self._stage(operation, 'executing')
                began = self.monotonic_clock()
                values = self.execute(operation)
                timing['wire_s'] = self.monotonic_clock()-began
                if operation.kind == 'verify' and values == originals and self.journal is not None:
                    self._stage(operation, 'clearing')
                    began = self.monotonic_clock()
                    self.journal.clear()
                    timing['clear_s'] = self.monotonic_clock()-began
                result = (operation, True, values, self.ros_clock(), self.monotonic_clock(), '')
                timing['success'] = True
            except Exception as exc:
                cancelled = isinstance(exc, OperationCancelled)
                result = (operation, False, {'cancelled': True} if cancelled else {},
                          self.ros_clock(), self.monotonic_clock(),
                          '{}: {}'.format(type(exc).__name__, exc))
                timing.update(success=False, cancelled=cancelled, reason=result[-1])
            self.diagnostics.put(timing)
            self.results.put(result)

    # 停止线程：结束接收任务并等待线程收尾
    def close(self):
        try:
            self.requests.put_nowait(None)
        except queue.Full:
            pass
