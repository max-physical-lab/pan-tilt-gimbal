# 01 — 歷史研究資料重置

## 結果

- 執行時間：`2026-10-03T01:58:25Z`
- 刪除範圍：`/Users/chenliangyu/project/pan-tilt-gimbal/experiments/research/<session-id>/`，只包含下列 39 個 UUID 直接子目錄。
- 已刪除 session：39 個；刪除前 manifest 為 `complete` 22 個、`failed` 17 個。
- 已刪除一般檔案：3,504 個，共 434,460,494 bytes。
- 刪除後核對：39 個 UUID session 目錄全部不存在，研究資料根目錄仍存在。

```text
05c3a17b-2617-47bc-b194-e536ff110e16
07739650-bd3f-4bae-90cb-7dbb67983669
0784452c-edd3-457e-b33f-72307ce8d3e4
07a12680-eae4-4446-9870-b83b58ed4106
21f20b53-43ed-4a1f-bcbd-1b8184756b86
2593f752-9e26-4786-ab70-70354cbe7ce0
2bca5cc7-4bed-4149-92f2-522ad6df4036
305c99cd-efbc-4c0d-a7da-cad1247b3b19
31be5129-764d-449d-b303-cbf3a6f80aac
32971654-7990-4d9b-85d3-2900fd48440a
3642c93f-09ec-4a25-b5be-fa020d3d3771
36937747-bafb-45e9-b690-80669f0bfe26
3ad63089-4c82-4853-8c97-42a4a69d3891
3db33bdb-2d10-4603-b9b8-f83713383de6
417a0fa8-55d9-43a4-a13a-89820e60eefc
46e22b47-e64b-45ae-99bf-da243158fdb6
480c33b5-8313-4590-bcd9-9f1ecc30a924
51e99375-72d5-4f62-87b3-9c6a5039460a
5201d7bf-2929-4eec-9444-20cd4a66b9f2
5cd3c20c-623f-421c-bbba-e9612f8c1de9
65e2a3b9-051f-45c1-881e-41fefe4d1fa9
675ba484-8a6e-4c8b-83e6-0fcb01198fac
740bca2c-bd9c-4de7-a975-9e62ff642e05
82562b1c-f449-490a-890b-2923ac58ef40
8d48bd3f-3c57-4bf0-8d7b-f9bccebf6d38
9abe3594-6e74-4cb3-9348-1713b5e21fd7
a9080f04-a512-45c4-b2bb-b96ac96303cb
b0363f79-f82e-4d94-80db-88cc81822213
b1f8fc3d-935e-4919-a2bb-3f4d02843b4c
b567abff-d076-487b-bbcc-418f35795747
bed54f09-be35-4c92-b044-9e8d6a837afe
c12c6daf-2cd4-485d-9f11-87a11970fcf6
c976214d-b58e-4474-a224-f94fe4160710
c9ec4f01-699c-42ad-9202-74f9d36bb11c
cb6717cb-1d4e-4696-800e-a77d214b363d
ce3238d6-dd21-4cbd-8ce2-e33c784ab195
d36b0100-e6b4-4d68-8fce-375c181dfbbf
e065ed19-b242-4534-bbcc-047bdef35576
ea589ca6-020e-4237-ab78-761bade9a44b
```

## 活動狀態與資料保留

沒有因活動中或狀態不明而保留的 session。刪除前，39 份 manifest 全是終止狀態；沒有 lock、PID 或 active 標記；`lsof` 未列出研究資料樹內的開啟檔案；本機程序檢查沒有研究 runtime。session 資料最新檔案時間為 `2026-10-02T18:24:43Z`，早於清理時間。

以下內容依範圍保留，並非 session UUID 目錄：

- `/Users/chenliangyu/project/pan-tilt-gimbal/experiments/research/progress-2026-10-03.md`
- `/Users/chenliangyu/project/pan-tilt-gimbal/experiments/deployments/` 的所有發布收據和故障證據
- 程式碼、設定、TODO、研究方法，以及其他 `experiments/` 子樹

部署資料清理前後均為 207 個檔案、3,398,001 bytes；按相對路徑和每個檔案 SHA-256 組成的樹快照相同：

`1f0850f01754ffebdab6221f7b562f1b2588541ad0937e5f54ae1ef951e0efb5`

## 驗證與限制

- 每個待刪路徑都明確列在清單中，並在刪除前解析驗證為 `experiments/research/` 的直接子目錄。
- 刪除後再次確認所有清單路徑均不存在、沒有剩餘 UUID session 目錄，且進度檔存在。
- 部署收據資料以檔案數、總 bytes 和檔案內容雜湊前後比對，結果一致。
- 這是主 checkout 本機資料清理；未部署、未操作馬達／CAN／GPIO，也未宣稱實機測試。
- 活動檢查涵蓋本機 manifest、檔案鎖標記、開啟中的檔案與程序清單；不是遠端 Lyra 執行狀態或硬體狀態讀回。
