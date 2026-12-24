# 滾珠機關

在瀏覽器裡玩的 3D 物理滾珠連鎖機關遊戲。打開後先選遊戲：

- **機關工坊**：在 3D 空間裡用底座、直支架、橫支架和結合鍵搭出立體的連鎖機關。有闖關、沙盒、測試三種模式。
- **機關牆**：整個畫面是一面洞洞牆，把機關掛進圓孔，讓球一路滾下來。有闖關和自由創作。

兩個遊戲各有 20 個關卡，可以使用斜坡、槓桿、滑輪組、齒輪齒條、輸送帶、凸輪、骨牌、磁鐵、彈簧、電路、雷射、音階鐵片等機關。作品和過關進度會存在自己的瀏覽器裡，兩個遊戲分開保存。也可以產生 6 碼儲存碼，之後輸入就能叫回作品；要跨裝置使用，請先完成 [cloud/README.md](cloud/README.md) 的設定。

## 在自己的電腦執行

不需要安裝套件或編譯，但要透過網頁伺服器開啟，直接點兩下 `index.html` 無法執行：

```
python3 -m http.server 8000
```

再用瀏覽器開啟 `http://localhost:8000`。需要網路連線（從 CDN 載入 Three.js、Rapier 與字型），以及支援 WebGL 的瀏覽器。

## 用 GitHub Pages 開放遊玩

在儲存庫的 Settings → Pages，Source 選 **Deploy from a branch**，Branch 選 `main` 和 `/ (root)`，按 Save。

## 檔案

| 檔案 | 內容 |
| --- | --- |
| `index.html` | 遊戲選單、版面與樣式 |
| `workshop/` | 機關工坊的程式 |
| `wall/` | 機關牆的程式 |
| `workshop.jpg`、`wall.jpg` | 選單圖片 |
| `save.js`、`config.js`、`cloud/` | 6 碼存檔與雲端設定 |

兩個資料夾的檔案名稱相同：`app.js` 編輯器與介面、`parts.js` 零件定義、`support.js` 支撐與重疊判定、`sim.js` 和 `extra.js` 物理模擬、`render.js` 3D 繪圖、`levels.js` 關卡與範例、`grand.js` 全機關大連鎖。

## 使用的函式庫

- [Three.js](https://threejs.org/) 0.187.0
- [Rapier](https://rapier.rs/)（`@dimforge/rapier3d-compat`）0.21.0
