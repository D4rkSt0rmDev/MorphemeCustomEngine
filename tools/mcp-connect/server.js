#!/usr/bin/env node
// MCP server bridging Claude <-> morpheme Connect 3.6.2.
// Each tool call writes a Lua script and runs `morphemeConnect.exe -nogui -script`,
// which executes it inside Connect's embedded Lua (5.0 / LuaPlus) and exits.
// Protocol: MCP over stdio, newline-delimited JSON-RPC 2.0. No dependencies.

'use strict';

const { execFile } = require('child_process');
const fs = require('fs');
const os = require('os');
const path = require('path');

// Path to morpheme Connect 3.6.2. Override with MC_EXE if the install moves.
// NOTE: the DLL license-patch (launcher.cpp / mcConnectBridge.exe) turned out to
// be unnecessary — mcn.export failing was NOT a license gate. The working export
// path is Connect's preview/process pipeline (see networks/export notes).
const CONNECT_EXE =
  process.env.MC_EXE ||
  'C:\\Program Files (x86)\\NaturalMotion\\morphemeConnect 3.6.2\\bin\\morphemeConnect.exe';

const SERVER_INFO = { name: 'morpheme-connect', version: '1.0.0' };

// ---------------------------------------------------------------------------
// Lua execution
// ---------------------------------------------------------------------------

let queue = Promise.resolve(); // serialize Connect launches

function runLuaInConnect(code, { gui = false, timeoutSec = 180 } = {}) {
  const job = () =>
    new Promise((resolve) => {
      const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'mcp-connect-'));
      const userPath = path.join(dir, 'user.lua');
      const wrapperPath = path.join(dir, 'wrapper.lua');
      const outPath = path.join(dir, 'out.txt');

      fs.writeFileSync(userPath, code, 'utf8');
      // Lua 5.0: vararg functions receive the `arg` table.
      fs.writeFileSync(
        wrapperPath,
        `local __lines = {}
local __realprint = print
print = function(...)
  local n = (arg and (arg.n or table.getn(arg))) or 0
  local parts = {}
  for i = 1, n do parts[i] = tostring(arg[i]) end
  table.insert(__lines, table.concat(parts, "\\t"))
end
local ok, ret = pcall(dofile, [[${userPath}]])
print = __realprint
local f = io.open([[${outPath}]], "w")
if ok then
  f:write("__MCP_OK__\\n")
  if ret ~= nil then table.insert(__lines, "return value: " .. tostring(ret)) end
else
  f:write("__MCP_ERROR__ " .. tostring(ret) .. "\\n")
end
f:write(table.concat(__lines, "\\n"))
f:close()
`,
        'utf8'
      );

      const args = gui ? ['-script', wrapperPath] : ['-nogui', '-script', wrapperPath];
      execFile(
        CONNECT_EXE,
        args,
        { timeout: timeoutSec * 1000, windowsHide: true },
        (err) => {
          let text;
          if (fs.existsSync(outPath)) {
            const raw = fs.readFileSync(outPath, 'utf8');
            if (raw.startsWith('__MCP_OK__')) {
              const body = raw.slice(raw.indexOf('\n') + 1);
              text = body.length ? body : '(ok, sin salida — usa print() para devolver datos)';
            } else {
              text = 'LUA ERROR: ' + raw.replace(/^__MCP_ERROR__ /, '');
            }
          } else if (err && err.killed) {
            text = `TIMEOUT: Connect no terminó en ${timeoutSec}s (proceso matado).`;
          } else {
            text =
              'Connect terminó sin producir salida (¿crash del script antes del wrapper?). ' +
              (err ? `exit: ${err.code ?? err.signal ?? err.message}` : 'exit: 0');
          }
          try {
            fs.rmSync(dir, { recursive: true, force: true });
          } catch (_) {}
          resolve({ text, isError: text.startsWith('LUA ERROR') || text.startsWith('TIMEOUT') });
        }
      );
    });

  queue = queue.then(job, job);
  return queue;
}

// ---------------------------------------------------------------------------
// Tools
// ---------------------------------------------------------------------------

const TOOLS = [
  {
    name: 'run_lua',
    description:
      'Ejecuta código Lua dentro de morpheme Connect 3.6.2 (headless, ~2-5 s por llamada; el proceso ' +
      'arranca y termina en cada llamada, así que el script debe ser autocontenido: abrir proyecto, ' +
      'operar, guardar). Lua 5.0 (LuaPlus). Usa print() para devolver datos. APIs disponibles: mcn ' +
      '(networks: crear/editar nodos, transiciones, control params), project, manifest, anim, target, ' +
      'nmx, rockstar, app, preferences, utils, components. Los scripts de referencia del API viven en ' +
      "'C:/Program Files (x86)/NaturalMotion/morphemeConnect 3.6.2/scripts/luaAPI/'.",
    inputSchema: {
      type: 'object',
      properties: {
        code: { type: 'string', description: 'Código Lua a ejecutar dentro de Connect.' },
        gui: {
          type: 'boolean',
          description:
            'Si true, arranca con interfaz visible (para scripts que necesitan viewport/preview). Default false (-nogui).',
        },
        timeout_sec: {
          type: 'number',
          description: 'Timeout en segundos (default 180). Súbelo para compilaciones largas.',
        },
      },
      required: ['code'],
    },
  },
];

async function callTool(name, args) {
  if (name === 'run_lua') {
    const { text, isError } = await runLuaInConnect(String(args.code ?? ''), {
      gui: !!args.gui,
      timeoutSec: Number(args.timeout_sec) > 0 ? Number(args.timeout_sec) : 180,
    });
    return { content: [{ type: 'text', text }], isError };
  }
  throw new Error(`unknown tool: ${name}`);
}

// ---------------------------------------------------------------------------
// MCP stdio plumbing (newline-delimited JSON-RPC 2.0)
// ---------------------------------------------------------------------------

function send(msg) {
  process.stdout.write(JSON.stringify(msg) + '\n');
}

let buffer = '';
process.stdin.setEncoding('utf8');
process.stdin.on('data', (chunk) => {
  buffer += chunk;
  let idx;
  while ((idx = buffer.indexOf('\n')) >= 0) {
    const line = buffer.slice(0, idx).trim();
    buffer = buffer.slice(idx + 1);
    if (line) handleMessage(line);
  }
});
let pending = 0;
process.stdin.on('end', () => {
  const tryExit = setInterval(() => {
    if (pending === 0) {
      clearInterval(tryExit);
      process.exit(0);
    }
  }, 50);
});

async function handleMessage(line) {
  let msg;
  try {
    msg = JSON.parse(line);
  } catch {
    return;
  }
  const { id, method, params } = msg;
  if (method === undefined) return; // response to us; we never send requests

  try {
    if (method === 'initialize') {
      send({
        jsonrpc: '2.0',
        id,
        result: {
          protocolVersion: params?.protocolVersion || '2024-11-05',
          capabilities: { tools: {} },
          serverInfo: SERVER_INFO,
        },
      });
    } else if (method === 'notifications/initialized' || method.startsWith('notifications/')) {
      // notifications need no response
    } else if (method === 'ping') {
      send({ jsonrpc: '2.0', id, result: {} });
    } else if (method === 'tools/list') {
      send({ jsonrpc: '2.0', id, result: { tools: TOOLS } });
    } else if (method === 'tools/call') {
      pending++;
      try {
        const result = await callTool(params.name, params.arguments || {});
        send({ jsonrpc: '2.0', id, result });
      } finally {
        pending--;
      }
    } else if (id !== undefined) {
      send({
        jsonrpc: '2.0',
        id,
        error: { code: -32601, message: `method not found: ${method}` },
      });
    }
  } catch (e) {
    if (id !== undefined) {
      send({ jsonrpc: '2.0', id, error: { code: -32603, message: String(e.message || e) } });
    }
  }
}
