#!/usr/bin/env bash
set -e

# 1. Daima repo ana dizinine geç (alt klasörlerden çağrılsa bile güvenli)
cd "$(dirname "${BASH_SOURCE[0]}")"

# 2. Git deposu kontrolü ve ilklendirme
if [ ! -d ".git" ]; then
    echo ">> Bu klasörde bir Git deposu bulunamadı. Başlatılıyor..."
    git init
    git branch -M main
    
    echo ""
    read -rp "GitHub Repo SSH/HTTPS linkini girin (örn: git@github.com:...): " REMOTE_URL
    if [ -n "$REMOTE_URL" ]; then
        git remote add origin "$REMOTE_URL"
        echo ">> Remote origin eklendi: $REMOTE_URL"
    fi
else
    if ! git remote | grep -q "^origin$"; then
        echo ""
        read -rp "origin adresi eksik. GitHub Repo SSH/HTTPS linkini girin: " REMOTE_URL
        if [ -n "$REMOTE_URL" ]; then
            git remote add origin "$REMOTE_URL"
            echo ">> Remote origin eklendi: $REMOTE_URL"
        fi
    fi
fi

# 3. Branch Seçimi / Yönetimi (Commit yapılmadan ÖNCE belirlenir)
CURRENT_BRANCH=$(git branch --show-current)
[ -z "$CURRENT_BRANCH" ] && CURRENT_BRANCH="main"

echo ""
echo "----------------------------------------"
echo "Mevcut Yerel Dalları (Branches):"
git branch --format="  * %(refname:short)"
echo "Şu an aktif dal: [$CURRENT_BRANCH]"
echo "----------------------------------------"
read -rp "Hangi dalda çalışmak/pushlamak istiyorsun? (Boş bırakırsan: '$CURRENT_BRANCH'): " TARGET_BRANCH

# Kullanıcı boş bırakırsa mevcut dalı korur
if [ -z "$TARGET_BRANCH" ]; then
    TARGET_BRANCH="$CURRENT_BRANCH"
fi

# Seçilen dal mevcut değilse yeni oluştur ve geç
if ! git show-ref --verify --quiet "refs/heads/$TARGET_BRANCH"; then
    echo ">> '$TARGET_BRANCH' adında yeni bir dal oluşturuluyor ve geçiş yapılıyor..."
    git checkout -b "$TARGET_BRANCH"
else
    if [ "$TARGET_BRANCH" != "$CURRENT_BRANCH" ]; then
        echo ">> '$TARGET_BRANCH' dalına geçiliyor..."
        git checkout "$TARGET_BRANCH"
    fi
fi

# 4. Değişiklikleri stage alanına alma
echo ""
echo ">> Değişiklikler taranıyor (git add .)..."
git add .

# Commit edilecek değişiklik var mı kontrolü
if git diff --cached --quiet; then
    echo ">> Commit edilecek yeni bir değişiklik bulunmuyor. İşlem sonlandırıldı."
    exit 0
fi

echo ">> Eklenecek dosyalar:"
git status --short

# 5. Commit mesajını kullanıcıdan alma
echo ""
read -rp "Commit mesajını girin: " COMMIT_MSG
if [ -z "$COMMIT_MSG" ]; then
    COMMIT_MSG="Update: $(date '+%Y-%m-%d %H:%M:%S')"
    echo ">> Boş bırakıldı, varsayılan mesaj atandı: '$COMMIT_MSG'"
fi

git commit -m "$COMMIT_MSG"

# 6. Remote kontrolü ve Güvenli Push
if git remote | grep -q "^origin$"; then
    echo ""
    echo ">> origin/$TARGET_BRANCH dalına pushlanıyor..."
    if ! git push -u origin "$TARGET_BRANCH"; then
        echo ""
        echo "!! Push reddedildi. Uzak depoda (GitHub) yerelde olmayan yeni değişiklikler olabilir."
        read -rp "Uzak değişiklikler çekilip birleştirilsin mi (git pull --rebase)? [E/h]: " CEVAP
        if [[ "$CEVAP" =~ ^[Ee]$ ]] || [ -z "$CEVAP" ]; then
            git pull --rebase origin "$TARGET_BRANCH"
            echo ">> Tekrar pushlanıyor..."
            git push -u origin "$TARGET_BRANCH"
            echo ">> Başarıyla gönderildi!"
        else
            echo "!! Push iptal edildi. Lütfen çakışmaları elle kontrol edin."
        fi
    else
        echo ">> Başarıyla gönderildi!"
    fi
else
    echo "!! origin adresi tanımlı olmadığı için pushlanamadı. Sadece yerel commit alındı."
fi
