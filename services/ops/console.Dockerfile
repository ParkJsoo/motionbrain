FROM node:24-bookworm-slim AS build
WORKDIR /app/web/ops
COPY web/ops/package*.json ./
RUN npm ci --no-audit --no-fund
COPY docs/assets/ /app/docs/assets/
COPY web/ops/ ./
RUN npm run build && npm prune --omit=dev --no-audit --no-fund

FROM node:24-bookworm-slim
WORKDIR /app
COPY --from=build /app/web/ops/node_modules ./node_modules
COPY --from=build /app/web/ops/dist ./dist
COPY web/ops/package.json web/ops/*.mjs ./
COPY web/ops/src/protocol.ts web/ops/src/simProtocol.ts web/ops/src/analysis.ts ./src/
USER node
CMD ["node", "--experimental-strip-types", "gateway.mjs", "--console", "--container"]
