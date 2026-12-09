#!/usr/bin/env python3
"""
Gera site/codigo.html (aba "Código comentado") a partir de site/codigo_modelo.html.

O modelo tem o texto dos comentários e diz quais trechos do repositório mostrar,
sem copiar o código à mão (assim o site não fica desatualizado):

    <!-- trecho id="cod-x" arquivo="agrobot_webots/config/ekf.yaml"
         de="odom0: /wheel/odom" ate="imu0_relative: true" -->

mostra da primeira linha que contém o texto de= até a primeira, depois dela,
que contém ate= (apos="texto" começa a busca depois da linha com esse texto;
mais="N" mostra N linhas além da do ate=).
Depois de um trecho, no texto:

    {L:texto}           link para a linha do trecho que contém o texto
    {L:texto..outro}    link para o intervalo de linhas
    {E:id}              link para a seção id da página de estudo (estudo.html),
                        com o título dela; {E:id|texto} com outro texto

Se um texto não for encontrado (o código mudou), o script para com erro e diz
qual. Ele também escreve em estudo.html, logo abaixo de cada seção citada, um
link de volta para os trechos que a citam (blocos <p class="ver-codigo">).

    python3 site/gerar_codigo.py
"""

import html
import keyword
import os
import re
import sys

SITE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(SITE)
MODELO = os.path.join(SITE, 'codigo_modelo.html')
SAIDA = os.path.join(SITE, 'codigo.html')
ESTUDO = os.path.join(SITE, 'estudo.html')
GITHUB = 'https://github.com/kkauems/ros2_gazebo_mestrado/blob/main/'

TRECHO = re.compile(r'<!--\s*trecho\s+(.*?)-->', re.S)
ATRIBUTO = re.compile(r'(\w+)="([^"]*)"')
REF = re.compile(r'\{([LE]):([^{}]+)\}')
H3 = re.compile(r'<h3 id="([^"]+)">(.*?)</h3>', re.S)
VER_CODIGO = re.compile(r'\n<p class="ver-codigo">.*?</p>')


class Erro(Exception):
    pass


# ---- realce de sintaxe -------------------------------------------------------

PY_TOKENS = re.compile(r'''
    (?P<com>\#[^\n]*)
  | (?P<str>[rbfRBF]{0,2}(?:"""[\s\S]*?"""|\'\'\'[\s\S]*?\'\'\'
                         |"(?:\\.|[^"\\\n])*"|'(?:\\.|[^'\\\n])*'))
  | (?P<num>\b\d+(?:\.\d*)?(?:[eE][-+]?\d+)?\b)
  | (?P<dec>@\w+)
  | (?P<id>[A-Za-z_]\w*)
''', re.X)

YAML_TOKENS = re.compile(r'''
    (?P<com>(?:(?<=\s)|^)\#[^\n]*)
  | (?P<chave>^[ \t]*(?:-[ \t]+)?[\w/.@-]+(?=:(?:\s|$)))
  | (?P<str>"(?:\\.|[^"\\\n])*"|'[^'\n]*')
  | (?P<num>(?<![\w.])-?\d+(?:\.\d*)?(?:[eE][-+]?\d+)?(?![\w.]))
  | (?P<kw>\b(?:true|false|null)\b)
''', re.X | re.M)

PY_BUILTINS = {'self', 'True', 'False', 'None'}


def tokens_python(texto):
    pos = 0
    anterior = ''
    for m in PY_TOKENS.finditer(texto):
        if m.start() > pos:
            yield None, texto[pos:m.start()]
        tipo = m.lastgroup
        valor = m.group()
        if tipo == 'id':
            if valor in PY_BUILTINS:
                tipo = 'kw2'
            elif keyword.iskeyword(valor):
                tipo = 'kw'
            elif anterior in ('def', 'class'):
                tipo = 'fn'
            else:
                tipo = None
            anterior = valor
        yield tipo, valor
        pos = m.end()
    if pos < len(texto):
        yield None, texto[pos:]


def tokens_yaml(texto):
    pos = 0
    for m in YAML_TOKENS.finditer(texto):
        if m.start() > pos:
            yield None, texto[pos:m.start()]
        yield m.lastgroup, m.group()
        pos = m.end()
    if pos < len(texto):
        yield None, texto[pos:]


def linhas_realcadas(texto, linguagem):
    """HTML de cada linha, com os spans fechados no fim de cada uma."""
    gerador = tokens_python if linguagem == 'py' else tokens_yaml
    linhas = ['']
    for tipo, valor in gerador(texto):
        partes = valor.split('\n')
        for k, parte in enumerate(partes):
            if k:
                linhas.append('')
            if parte:
                escapado = html.escape(parte, quote=False)
                linhas[-1] += (f'<span class="t-{tipo}">{escapado}</span>'
                               if tipo else escapado)
    return linhas


# ---- trechos -----------------------------------------------------------------

def ler_arquivo(caminho, cache={}):
    if caminho not in cache:
        completo = os.path.join(REPO, caminho)
        if not os.path.isfile(completo):
            raise Erro(f'arquivo não existe: {caminho}')
        with open(completo, encoding='utf-8') as f:
            cache[caminho] = f.read().split('\n')
    return cache[caminho]


def achar(linhas, texto, inicio, onde):
    for i in range(inicio, len(linhas)):
        if texto in linhas[i]:
            return i
    raise Erro(f'"{texto}" não encontrado em {onde}')


class Trecho:
    def __init__(self, atributos):
        for chave in ('id', 'arquivo', 'de', 'ate'):
            if chave not in atributos:
                raise Erro(f'trecho sem {chave}=: {atributos}')
        self.id = atributos['id']
        self.arquivo = atributos['arquivo']
        linhas = ler_arquivo(self.arquivo)
        onde = self.arquivo
        inicio = 0
        if 'apos' in atributos:
            inicio = achar(linhas, atributos['apos'], 0, onde) + 1
        self.a = achar(linhas, atributos['de'], inicio, onde)
        self.b = achar(linhas, atributos['ate'], self.a, onde)
        self.b += int(atributos.get('mais', 0))
        self.linhas = linhas
        self.linguagem = 'py' if self.arquivo.endswith('.py') else 'yaml'

    def numero(self, texto):
        for i in range(self.a, self.b + 1):
            if texto in self.linhas[i]:
                return i + 1
        raise Erro(f'{self.id}: "{texto}" não está no trecho '
                   f'({self.arquivo}, linhas {self.a + 1}-{self.b + 1})')

    def html(self):
        texto = '\n'.join(self.linhas[self.a:self.b + 1])
        corpo = []
        for n, conteudo in enumerate(
                linhas_realcadas(texto, self.linguagem), start=self.a + 1):
            corpo.append(f'<span class="l" id="{self.id}-{n}" data-n="{n}">'
                         f'{conteudo}</span>')
        url = f'{GITHUB}{self.arquivo}#L{self.a + 1}-L{self.b + 1}'
        return (
            f'<figure class="trecho">\n'
            f'<figcaption><code>{html.escape(self.arquivo)}</code>'
            f'<span>linhas {self.a + 1}–{self.b + 1}</span>'
            f'<a href="{url}" target="_blank" rel="noopener">ver no GitHub ↗</a>'
            f'</figcaption>\n'
            f'<pre class="cod {self.linguagem}"><code>'
            + ''.join(corpo) +
            '</code></pre>\n</figure>')


# ---- página de estudo --------------------------------------------------------

def titulos_estudo(texto):
    """id -> título (texto puro) de cada elemento com id da página de estudo."""
    titulos = {}
    for m in re.finditer(r'<(h[1-4]|section|details)[^>]*\bid="([^"]+)"[^>]*>',
                         texto):
        tag, ident = m.groups()
        resto = texto[m.end():m.end() + 2000]
        if tag == 'section':
            t = re.search(r'<h2>(.*?)</h2>', resto, re.S)
        elif tag == 'details':
            t = re.search(r'<summary>(.*?)</summary>', resto, re.S)
        else:
            t = re.match(r'(.*?)</' + tag + '>', resto, re.S)
        bruto = t.group(1) if t else ident
        titulos[ident] = html.unescape(re.sub(r'<[^>]+>', '', bruto)).strip()
    for m in re.finditer(r'<span id="([^"]+)"></span>', texto):
        titulos.setdefault(m.group(1), m.group(1))
    return titulos


def gerar():
    with open(MODELO, encoding='utf-8') as f:
        modelo = f.read()
    with open(ESTUDO, encoding='utf-8') as f:
        estudo = VER_CODIGO.sub('', f.read())
    titulos = titulos_estudo(estudo)

    atual = None            # último trecho, para os {L:...}
    secao = None            # h3 atual do modelo, para os links de volta
    titulo_secao = {}
    citacoes = {}           # id do estudo -> [h3 do código que o citam]
    saida = []
    pos = 0
    # Percorre o modelo em ordem: trechos, títulos e referências.
    eventos = sorted(
        [(m.start(), m.end(), 'trecho', m) for m in TRECHO.finditer(modelo)]
        + [(m.start(), m.end(), 'h3', m) for m in H3.finditer(modelo)]
        + [(m.start(), m.end(), 'ref', m) for m in REF.finditer(modelo)],
        key=lambda e: e[0])
    for inicio, fim, tipo, m in eventos:
        if inicio < pos:
            continue
        saida.append(modelo[pos:inicio])
        pos = fim
        if tipo == 'trecho':
            atual = Trecho({k: html.unescape(v) for k, v in
                            ATRIBUTO.findall(m.group(1))})
            saida.append(atual.html())
        elif tipo == 'h3':
            secao = m.group(1)
            titulo_secao[secao] = re.sub(r'<[^>]+>', '', m.group(2)).strip()
            saida.append(m.group())
        elif m.group(1) == 'L':
            if atual is None:
                raise Erro(f'{{L:{m.group(2)}}} antes de qualquer trecho')
            partes = m.group(2).split('..')
            a = atual.numero(partes[0])
            b = atual.numero(partes[1]) if len(partes) > 1 else a
            texto = f'L{a}–{b}' if b != a else f'L{a}'
            saida.append(f'<a class="lref" href="#{atual.id}-{a}" '
                         f'data-ate="{b}">{texto}</a>')
        else:
            ident, _, texto = m.group(2).partition('|')
            if ident not in titulos:
                raise Erro(f'{{E:{ident}}}: estudo.html não tem esse id')
            texto = texto or titulos[ident]
            saida.append(f'<a class="eref" href="estudo.html#{ident}">'
                         f'{html.escape(texto, quote=False)}</a>')
            if secao and secao not in citacoes.setdefault(ident, []):
                citacoes[ident].append(secao)
    saida.append(modelo[pos:])
    pagina = ''.join(saida)
    pagina = pagina.replace(
        '<!-- Modelo de codigo.html', '<!-- GERADO por site/gerar_codigo.py a '
        'partir de site/codigo_modelo.html: não edite aqui. Modelo de '
        'codigo.html', 1)

    # Links de volta, logo abaixo de cada h3 citado no estudo.
    def volta(m):
        ident = m.group(1)
        if ident not in citacoes:
            return m.group()
        links = ' · '.join(
            f'<a href="codigo.html#{s}">{html.escape(titulo_secao[s], quote=False)}</a>'
            for s in citacoes[ident])
        return (m.group() + '\n<p class="ver-codigo"><span>Código comentado'
                '</span> ' + links + '</p>')
    estudo = H3.sub(volta, estudo)

    with open(SAIDA, 'w', encoding='utf-8') as f:
        f.write(pagina)
    with open(ESTUDO, 'w', encoding='utf-8') as f:
        f.write(estudo)
    trechos = len(TRECHO.findall(modelo))
    print(f'{SAIDA}: {trechos} trechos; {len(citacoes)} seções do estudo '
          'com link de volta.')


if __name__ == '__main__':
    try:
        gerar()
    except Erro as erro:
        sys.exit(f'gerar_codigo.py: {erro}')
