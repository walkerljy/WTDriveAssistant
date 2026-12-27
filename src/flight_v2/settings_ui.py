import tkinter as tk
from copy import deepcopy
from tkinter import ttk

from .preferences import KEY_CODES, save_preferences


HOTKEY_LABELS = {'engage': '飞控接管', 'release': '退出接管', 'track': '自动瞄准开关', 'quit': '关闭联合程序'}
BASIC_FIELDS = {'min_ias': '接管最低 IAS (km/h)', 'max_ias': '接管最高 IAS (km/h)',
                'max_aoa': '最大迎角 (°)', 'yaw_assist': '基础方向舵辅助 (0–0.30)'}
NODE_FIELDS = {'kp': '角速度比例增益 Kp', 'ki': '角速度积分增益 Ki', 'trim': '配平杆量',
               'rate_deg': '目标角速度上限 (°/s)'}
CAPTURE_FIELDS = {
    'rate_gain': ('航向误差增益', .55), 'max_rate': ('航向变化率上限 (°/s)', 7.5),
    'feedforward': ('方向舵前馈', .11), 'rate_kp': ('航向率反馈增益', .045),
    'limit': ('方向舵辅助上限', .24),
}
MANEUVER_FIELDS = {
    'bank_deg': ('最大目标坡度 (°)', 68), 'bank_gain': ('目标坡度增益', 2.0),
    'pitch_gain': ('大偏差俯仰增益', 2.2), 'roll_brake': ('滚转参考制动 (°/s²)', 35),
    'pitch_brake': ('俯仰参考制动 (°/s²)', 20), 'pitch_boost': ('大偏差俯仰 Kp 倍数', 1.45),
}


def field(parent, row, label, variable):
    ttk.Label(parent, text=label).grid(row=row, column=0, sticky='w', padx=(0, 16), pady=5)
    ttk.Entry(parent, textvariable=variable, width=12).grid(row=row, column=1, sticky='w', pady=5)


class ProfileEditor(ttk.Frame):
    def __init__(self, parent, profile):
        super().__init__(parent)
        self.original = profile
        tabs = ttk.Notebook(self)
        tabs.pack(fill='both', expand=True)
        basics = ttk.Frame(tabs, padding=18)
        speeds = ttk.Frame(tabs, padding=18)
        advanced = ttk.Frame(tabs, padding=18)
        for tab, label in ((basics, '基本参数'), (speeds, '空速节点'), (advanced, '航向捕获与机动')):
            tabs.add(tab, text=label)

        self.basic = {}
        for index, (key, label) in enumerate(BASIC_FIELDS.items()):
            self.basic[key] = tk.StringVar(self, value=profile.get(key, 12 if key == 'max_aoa' else 0))
            field(basics, index, label, self.basic[key])
        self.signs = [tk.StringVar(self, value=value) for value in profile.get('axis_signs', [1, 1, 1])]
        for index, (label, variable) in enumerate(zip(('滚转', '俯仰', '偏航'), self.signs), start=len(BASIC_FIELDS)):
            ttk.Label(basics, text=f'{label}轴方向').grid(row=index, column=0, sticky='w', pady=5)
            ttk.Combobox(basics, textvariable=variable, values=('1', '-1'), state='readonly', width=10).grid(
                row=index, column=1, sticky='w', pady=5)
        ttk.Label(basics, text='全包线模式会跳过 IAS 和迎角接管门槛。', style='Hint.TLabel').grid(
            row=7, columnspan=2, sticky='w', pady=(14, 0))

        self.nodes = [self.make_node(node) for node in profile['nodes']]
        bar = ttk.Frame(speeds)
        bar.pack(fill='x', pady=(0, 12))
        ttk.Label(bar, text='空速节点').pack(side='left', padx=(0, 9))
        self.node_choice = ttk.Combobox(bar, state='readonly', width=18)
        self.node_choice.pack(side='left')
        self.node_choice.bind('<<ComboboxSelected>>', lambda _: self.show_node())
        ttk.Button(bar, text='复制节点', command=self.add_node).pack(side='left', padx=8)
        self.remove_button = ttk.Button(bar, text='删除节点', command=self.remove_node)
        self.remove_button.pack(side='left')
        self.node_form = ttk.Frame(speeds)
        self.node_form.pack(fill='x')
        self.select_node(0)
        ttk.Label(speeds, text='速度节点按 IAS 排序并插值。Ki 仅在启动时开启积分后生效。', style='Hint.TLabel').pack(
            anchor='w', pady=(14, 0))

        self.options = {}
        for column, (key, label, fields) in enumerate((('heading_capture', '航向捕获', CAPTURE_FIELDS),
                                                       ('maneuver', '机动调度', MANEUVER_FIELDS))):
            group = ttk.LabelFrame(advanced, text=label, padding=12)
            group.grid(row=0, column=column, sticky='nsew', padx=(0, 12) if column == 0 else 0)
            advanced.columnconfigure(column, weight=1)
            enabled = tk.BooleanVar(self, value=key in profile)
            values = {name: tk.StringVar(self, value=profile.get(key, {}).get(name, default))
                      for name, (_, default) in fields.items()}
            ttk.Checkbutton(group, text='启用', variable=enabled).grid(row=0, columnspan=2, sticky='w', pady=(0, 8))
            for row, (name, (field_label, _)) in enumerate(fields.items(), 1):
                field(group, row, field_label, values[name])
            self.options[key] = enabled, values
        ttk.Label(advanced, text='机动调度需要开启航向捕获。启用航向捕获时，基础方向舵辅助须设为 0。',
                  style='Hint.TLabel').grid(row=1, columnspan=2, sticky='w', pady=14)

    def make_node(self, data):
        return {key: [tk.StringVar(self, value=v) for v in value] if isinstance(value, list)
                else tk.StringVar(self, value=value) for key, value in data.items() if key == 'ias' or key in NODE_FIELDS}

    def select_node(self, index):
        self.node_choice['values'] = tuple(f'节点 {index + 1} · {node["ias"].get()} km/h'
                                           for index, node in enumerate(self.nodes))
        self.node_choice.current(index)
        self.remove_button.state(['disabled'] if len(self.nodes) == 1 else ['!disabled'])
        self.show_node()

    def show_node(self):
        for widget in self.node_form.winfo_children():
            widget.destroy()
        node = self.nodes[self.node_choice.current()]
        field(self.node_form, 0, '指示空速 IAS (km/h)', node['ias'])
        for index, axis in enumerate(('滚转', '俯仰', '偏航'), 1):
            ttk.Label(self.node_form, text=axis).grid(row=1, column=index, sticky='w', pady=6)
        for row, (key, label) in enumerate(NODE_FIELDS.items(), 2):
            ttk.Label(self.node_form, text=label).grid(row=row, column=0, sticky='w', padx=(0, 16), pady=5)
            for column, value in enumerate(node[key], 1):
                ttk.Entry(self.node_form, textvariable=value, width=12).grid(row=row, column=column, sticky='w', padx=(0, 10))

    def add_node(self):
        self.nodes.append(self.make_node(self.read_node(self.nodes[self.node_choice.current()], str)))
        self.select_node(len(self.nodes) - 1)

    def remove_node(self):
        index = self.node_choice.current()
        if len(self.nodes) > 1:
            del self.nodes[index]
            self.select_node(min(index, len(self.nodes) - 1))

    @staticmethod
    def read_node(node, convert=float):
        return {key: [convert(v.get()) for v in value] if isinstance(value, list) else convert(value.get())
                for key, value in node.items()}

    def read(self):
        data = deepcopy(self.original)
        data.update({key: float(value.get()) for key, value in self.basic.items()})
        data['axis_signs'] = [int(sign.get()) for sign in self.signs]
        data['nodes'] = sorted((self.read_node(node) for node in self.nodes), key=lambda node: node['ias'])
        for key, (enabled, values) in self.options.items():
            if enabled.get():
                data[key] = {name: float(value.get()) for name, value in values.items()}
            else:
                data.pop(key, None)
        return data


class SettingsWindow:
    def __init__(self, root, path, hotkeys, profiles):
        self.path = path
        root.title('WTDriveAssistant · 联合版设置')
        style = ttk.Style(root)
        style.configure('Title.TLabel', font=('Segoe UI', 18, 'bold'))
        style.configure('Hint.TLabel', foreground='#4b5d72')
        body = ttk.Frame(root, padding=20)
        body.pack(fill='both', expand=True)
        ttk.Label(body, text='联合版设置', style='Title.TLabel').pack(anchor='w')
        ttk.Label(body, text='快捷键和各机型的控制参数。保存后重启联合版生效。', style='Hint.TLabel').pack(
            anchor='w', pady=(4, 14))

        tabs = ttk.Notebook(body)
        tabs.pack(fill='both', expand=True)
        keys = ttk.Frame(tabs, padding=18)
        control = ttk.Frame(tabs, padding=12)
        tabs.add(keys, text='快捷键')
        tabs.add(control, text='飞控参数')
        self.keys = {action: tk.StringVar(root, value=hotkeys[action]) for action in HOTKEY_LABELS}
        for row, (action, label) in enumerate(HOTKEY_LABELS.items()):
            ttk.Label(keys, text=label).grid(row=row, column=0, sticky='w', padx=(0, 26), pady=8)
            ttk.Combobox(keys, textvariable=self.keys[action], state='readonly', values=tuple(KEY_CODES), width=12).grid(
                row=row, column=1, sticky='w')
        ttk.Label(keys, text='Esc 始终退出接管。M 和 Tab 保留给游戏菜单。', style='Hint.TLabel').grid(
            row=4, columnspan=2, sticky='w', pady=10)

        selector = ttk.Frame(control)
        selector.pack(fill='x', pady=(0, 10))
        ttk.Label(selector, text='机型配置').pack(side='left', padx=(0, 10))
        choice = ttk.Combobox(selector, values=tuple(profiles), state='readonly', width=28)
        choice.pack(side='left')
        ttk.Label(selector, text='default 适用于没有专用配置的机型', style='Hint.TLabel').pack(side='left', padx=12)
        panel = ttk.Frame(control)
        panel.pack(fill='both', expand=True)
        panel.columnconfigure(0, weight=1)
        panel.rowconfigure(0, weight=1)
        self.editors = {name: ProfileEditor(panel, profile) for name, profile in profiles.items()}
        for editor in self.editors.values():
            editor.grid(row=0, column=0, sticky='nsew')
        choice.bind('<<ComboboxSelected>>', lambda _: self.editors[choice.get()].tkraise())
        choice.set('il_28_china' if 'il_28_china' in profiles else 'default')
        self.editors[choice.get()].tkraise()

        footer = ttk.Frame(body)
        footer.pack(fill='x', pady=(14, 0))
        self.status = tk.StringVar(root)
        self.status_label = ttk.Label(footer, textvariable=self.status, wraplength=565)
        self.status_label.pack(side='left', fill='x', expand=True)
        ttk.Button(footer, text='保存设置', command=self.save).pack(side='right', padx=(10, 0))
        ttk.Button(footer, text='关闭', command=root.destroy).pack(side='right')
        root.update_idletasks()
        root.minsize(root.winfo_reqwidth(), root.winfo_reqheight())

    def save(self):
        try:
            profiles = {}
            for name, editor in self.editors.items():
                try:
                    profiles[name] = editor.read()
                except ValueError as error:
                    raise ValueError(f'{name} 的飞控参数必须是数值') from error
            save_preferences(self.path, {action: value.get() for action, value in self.keys.items()}, profiles)
        except (OSError, ValueError) as error:
            self.status_label.configure(foreground='#a12622')
            self.status.set(str(error))
        else:
            self.status_label.configure(foreground='#17643a')
            self.status.set('设置已保存，重启联合版生效。')


def open_settings(path, hotkeys, profiles):
    root = tk.Tk()
    SettingsWindow(root, path, hotkeys, profiles)
    root.mainloop()
