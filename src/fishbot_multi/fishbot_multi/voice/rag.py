"""极简知识库（RAG-lite）：场地规则、操作手册按段落切块，按关键词相关性检索。

不引入向量库：现场资料就几个 md 文件，关键词 + 汉字 bigram 打分足够，
而且没有网络也能跑。以后要上向量检索，只要保持 ``search()`` 接口。
"""

import os
import re

__all__ = ['KnowledgeBase']

_ASCII_WORD = re.compile(r'[a-z0-9_]+')
_CJK = re.compile(r'[\u4e00-\u9fff]+')


def tokenize(text):
    text = text.lower()
    tokens = set(_ASCII_WORD.findall(text))
    for chunk in _CJK.findall(text):
        if len(chunk) == 1:
            tokens.add(chunk)
        for i in range(len(chunk) - 1):
            tokens.add(chunk[i:i + 2])
    return tokens


class KnowledgeBase:
    """从目录加载 md/txt，按标题切块。"""

    def __init__(self, root='', max_chars=1200):
        self.root = root
        self.max_chars = int(max_chars)
        self.chunks = []
        if root:
            self.load(root)

    def load(self, root):
        self.root = root
        self.chunks = []
        if not os.path.isdir(root):
            return 0
        for name in sorted(os.listdir(root)):
            if not name.lower().endswith(('.md', '.txt')):
                continue
            path = os.path.join(root, name)
            try:
                with open(path, encoding='utf-8') as fh:
                    text = fh.read()
            except OSError:
                continue
            self.chunks.extend(self._split(text, name))
        return len(self.chunks)

    @staticmethod
    def _split(text, source):
        """按 ``## 标题`` 切段；没有标题就整篇算一块。"""
        parts = re.split(r'\n(?=##\s+)', text.strip())
        chunks = []
        for part in parts:
            part = part.strip()
            if not part:
                continue
            first = part.splitlines()[0].lstrip('# ').strip()
            chunks.append({
                'source': source,
                'title': first[:40],
                'text': part,
                'tokens': tokenize(part),
            })
        return chunks

    def search(self, query, top_k=3):
        """返回拼好的资料文本；没有命中返回空串。"""
        query_tokens = tokenize(query)
        if not query_tokens or not self.chunks:
            return ''
        scored = []
        for chunk in self.chunks:
            hit = len(query_tokens & chunk['tokens'])
            if hit:
                scored.append((hit / (len(chunk['tokens']) ** 0.5), chunk))
        scored.sort(key=lambda item: item[0], reverse=True)

        picked, used, budget = [], set(), self.max_chars
        for _, chunk in scored[:max(top_k * 2, top_k)]:
            if chunk['source'] in used:
                continue
            text = chunk['text']
            if len(text) > budget:
                text = text[:budget]
            picked.append(text)
            used.add(chunk['source'])
            budget -= len(text)
            if budget <= 0 or len(picked) >= top_k:
                break
        return '\n\n'.join(picked)