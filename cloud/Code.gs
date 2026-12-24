// 滾珠機關：6 碼雲端存檔（Google Apps Script，資料存在綁定的試算表）
const SHEET = 'works', MAX = 200000, CELL = 45000, LIMIT = 20000;

function sheet_() {
  const ss = SpreadsheetApp.getActiveSpreadsheet();
  return ss.getSheetByName(SHEET) || ss.insertSheet(SHEET);
}
function find_(sh, code) {
  if (!sh.getLastRow()) return 0;
  const c = sh.getRange(1, 1, sh.getLastRow(), 1).createTextFinder('c' + code).matchEntireCell(true).findNext();
  return c ? c.getRow() : 0;
}
function out_(o) {
  return ContentService.createTextOutput(JSON.stringify(o)).setMimeType(ContentService.MimeType.JSON);
}
// 叫回作品：?code=123456
function doGet(e) {
  const code = String((e.parameter || {}).code || '');
  if (!/^\d{6}$/.test(code)) return out_({ error: 'bad' });
  const sh = sheet_(), r = find_(sh, code);
  if (!r) return out_({ error: 'none' });
  const v = sh.getRange(r, 1, 1, sh.getLastColumn()).getValues()[0];
  return out_({ g: v[1], p: v.slice(3).join('') });
}
// 存作品：內容是 {g:'workshop' 或 'wall', p:'零件資料'}，每次都給新的碼，不會蓋掉別人的
function doPost(e) {
  let b;
  try { b = JSON.parse(e.postData.contents); } catch (x) { return out_({ error: 'bad' }); }
  if (['workshop', 'wall'].indexOf(b.g) < 0 || typeof b.p !== 'string' || b.p.length > MAX || b.p[0] !== '[') return out_({ error: 'bad' });
  const lock = LockService.getScriptLock();
  lock.waitLock(20000);
  try {
    const sh = sheet_();
    if (sh.getLastRow() >= LIMIT) return out_({ error: 'full' });
    let code;
    do { code = String(Math.floor(100000 + Math.random() * 900000)); } while (find_(sh, code));
    const parts = [];
    for (let i = 0; i < b.p.length; i += CELL) parts.push(b.p.slice(i, i + CELL));
    sh.appendRow(['c' + code, b.g, new Date()].concat(parts));
    return out_({ code: code });
  } finally { lock.releaseLock(); }
}
